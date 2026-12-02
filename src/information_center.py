"""规划层与控制层之间的共享内存数据定义。

数据流向：
1. Rob_Ref_Data：规划层或遥控程序写入，控制层读取；
2. Rob_Kin_Data：控制层写入，规划层读取。

本模块只定义共享内存的数据契约与基础读写函数，不包含视觉共享内存。
所有读写进程必须使用完全一致的结构体字段顺序、字段类型和字节数。
"""

import atexit
import ctypes
import os
import time
from multiprocessing import Lock, shared_memory


# ==================== 共享内存配置 ====================

# 控制层写入、规划层读取的运动学数据
ROB_KIN_DATA_SHM_NAME = "rob_kin_data_shm"
ROB_KIN_DATA_SIZE = 404

# 规划层或遥控程序写入、控制层读取的参考指令
ROB_REF_DATA_SHM_NAME = "rob_ref_data_shm"
ROB_REF_DATA_SIZE = 296

# 缓存当前进程已经连接的共享内存句柄
SHM_HANDLES = {}

# 为兼容现有调用代码保留这两个锁。
# 注意：不同进程分别 import 本模块时得到的并不是同一把锁，因此它们只能
# 保护单个进程内的多线程访问，不能保证两个独立进程之间的整帧原子性。
rob_kin_data_lock = Lock()
rob_ref_data_lock = Lock()


# ==================== 共享内存结构体 ====================

class Rob_Kin_Data(ctypes.Structure):
    """控制层输出给规划层的机器人运动学状态，共404字节。

    4×4齐次变换矩阵均以一维float32[16]保存。写入与读取两端必须约定
    相同的行优先/列优先展开方式。
    """

    _pack_ = 1
    _fields_ = [
        ("FP_T_C", ctypes.c_float * 16),
        ("G_T_FP", ctypes.c_float * 16),
        ("FP_T_LeftHand", ctypes.c_float * 16),
        ("FP_T_RightHand", ctypes.c_float * 16),
        ("G_T_LeftHand", ctypes.c_float * 16),
        ("G_T_RightHand", ctypes.c_float * 16),
        ("s", ctypes.c_float),
        ("ds", ctypes.c_float),
        ("phi", ctypes.c_float),
        ("dphi", ctypes.c_float),
        ("h", ctypes.c_float),
    ]


class Rob_Ref_Data(ctypes.Structure):
    """规划层或遥控程序输出给控制层的参考指令，共296字节。"""

    _pack_ = 1
    _fields_ = [
        ("code", ctypes.c_int32),
        ("s", ctypes.c_float),
        ("ds", ctypes.c_float),
        ("phi", ctypes.c_float),
        ("dphi", ctypes.c_float),
        ("h", ctypes.c_float),
        ("lefthand_fp", ctypes.c_float * 16),
        ("righthand_fp", ctypes.c_float * 16),
        ("lefthand_world", ctypes.c_float * 16),
        ("righthand_world", ctypes.c_float * 16),
        ("axis_l", ctypes.c_float),
        ("axis_r", ctypes.c_float),
        ("axis_force_l", ctypes.c_float),
        ("axis_force_r", ctypes.c_float),
    ]


# 模块导入时立即检查结构体布局，避免控制层和规划层静默使用错误协议。
assert ctypes.sizeof(Rob_Kin_Data) == ROB_KIN_DATA_SIZE, (
    f"Rob_Kin_Data大小错误：实际{ctypes.sizeof(Rob_Kin_Data)}字节，"
    f"期望{ROB_KIN_DATA_SIZE}字节"
)
assert ctypes.sizeof(Rob_Ref_Data) == ROB_REF_DATA_SIZE, (
    f"Rob_Ref_Data大小错误：实际{ctypes.sizeof(Rob_Ref_Data)}字节，"
    f"期望{ROB_REF_DATA_SIZE}字节"
)


# ==================== 共享内存管理 ====================

def _is_shm_closed(shm):
    """兼容不同Python版本，判断共享内存句柄是否已经关闭。"""

    closed_flag = getattr(shm, "_closed", None)
    if isinstance(closed_flag, bool):
        return closed_flag

    mmap_obj = getattr(shm, "_mmap", None)
    return bool(mmap_obj is not None and getattr(mmap_obj, "closed", False))


def _detach_from_resource_tracker(shm):
    """避免某个客户端进程退出时自动unlink仍被其他进程使用的共享内存。"""

    try:
        from multiprocessing import resource_tracker

        tracked_name = getattr(shm, "_name", None) or f"/{shm.name}"
        resource_tracker.unregister(tracked_name, "shared_memory")
    except Exception:
        # 兼容不同Python实现；失败时不影响本次共享内存读写。
        pass


def get_shared_memory(name, size, timeout=10.0):
    """连接同名共享内存；若不存在则创建并清零。

    Args:
        name: 共享内存名称。
        size: 期望的协议字节数。
        timeout: 连接或创建的最长等待时间，单位为秒。

    Returns:
        multiprocessing.shared_memory.SharedMemory对象。

    Raises:
        RuntimeError: 已存在的共享内存尺寸与当前协议不一致。
        TimeoutError: 超时后仍未能连接或创建共享内存。
    """

    cached_shm = SHM_HANDLES.get(name)
    if cached_shm is not None and not _is_shm_closed(cached_shm):
        if cached_shm.size != size:
            raise RuntimeError(
                f"缓存的共享内存{name!r}大小为{cached_shm.size}字节，"
                f"期望{size}字节"
            )
        return cached_shm

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            shm = shared_memory.SharedMemory(name=name, create=False)
            _detach_from_resource_tracker(shm)

            if shm.size != size:
                actual_size = shm.size
                shm.close()
                raise RuntimeError(
                    f"共享内存{name!r}大小为{actual_size}字节，"
                    f"期望{size}字节。请先停止相关进程并清理旧共享内存。"
                )

            SHM_HANDLES[name] = shm
            print(f"已连接共享内存：{name}（{size}字节）")
            return shm

        except FileNotFoundError:
            try:
                shm = shared_memory.SharedMemory(
                    name=name,
                    create=True,
                    size=size,
                )
                _detach_from_resource_tracker(shm)
                shm.buf[:size] = b"\x00" * size
                SHM_HANDLES[name] = shm
                print(
                    f"已创建共享内存：{name}（{size}字节，"
                    f"进程ID={os.getpid()}）"
                )
                return shm
            except FileExistsError:
                # 另一进程在本进程创建期间已经创建成功，重新尝试连接。
                continue

        time.sleep(0.1)

    raise TimeoutError(f"打开共享内存{name!r}超时")


def write_struct_to_shm(shm, struct_obj, size):
    """将一个ctypes结构体完整写入共享内存。"""

    if _is_shm_closed(shm):
        raise RuntimeError(f"共享内存{shm.name!r}已经关闭")

    struct_size = ctypes.sizeof(struct_obj)
    if struct_size != size:
        raise ValueError(
            f"写入结构体大小为{struct_size}字节，指定写入大小为{size}字节"
        )
    if shm.size < size:
        raise RuntimeError(
            f"共享内存{shm.name!r}只有{shm.size}字节，无法写入{size}字节"
        )

    raw = ctypes.string_at(ctypes.addressof(struct_obj), size)
    shm.buf[:size] = raw


def read_struct_from_shm(shm, struct_cls, size):
    """从共享内存复制一帧数据并解析为指定ctypes结构体。"""

    if _is_shm_closed(shm):
        raise RuntimeError(f"共享内存{shm.name!r}已经关闭")

    struct_size = ctypes.sizeof(struct_cls)
    if struct_size != size:
        raise ValueError(
            f"目标结构体大小为{struct_size}字节，指定读取大小为{size}字节"
        )
    if shm.size < size:
        raise RuntimeError(
            f"共享内存{shm.name!r}只有{shm.size}字节，无法读取{size}字节"
        )

    result = struct_cls()
    raw = bytes(shm.buf[:size])
    ctypes.memmove(ctypes.addressof(result), raw, size)
    return result


def release_all_shm():
    """关闭当前进程持有的全部共享内存句柄，但不销毁共享内存名称。"""

    for shm in list(SHM_HANDLES.values()):
        if not _is_shm_closed(shm):
            try:
                shm.close()
            except Exception:
                pass
    SHM_HANDLES.clear()


atexit.register(release_all_shm)
