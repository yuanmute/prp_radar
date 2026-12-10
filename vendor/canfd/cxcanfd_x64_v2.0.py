# 文件作用：厂商 Windows x64 CAN/CANFD 双通道收发和滤波演示，
# 用于检查 DLL 接口、波特率配置、通道连线以及发送/接收流程。
# 本文件没有独立的 Python 函数，演示流程在模块顶层调用以下 SDK 接口。
#
# 重要结构：
# - VCI_INIT_CONFIG / VCI_CAN_OBJ：旧 CAN 接口的初始化参数和报文布局。
# - _ZCAN_CHANNEL_CAN_INIT_CONFIG / _ZCAN_CHANNEL_CANFD_INIT_CONFIG：
#   分别表示经典 CAN 与 CANFD 的通道参数。
# - _ZCAN_CHANNEL_INIT_CONFIG / ZCAN_CHANNEL_INIT_CONFIG：封装通道配置联合体
#   与 CAN 类型，传给通道初始化接口。
# - ZCAN_CAN_FRAME / ZCAN_CANFD_FRAME：分别描述经典 CAN 与 CANFD 帧布局。
# - ZCAN_Transmit_Data / ZCAN_TransmitFD_Data：发送帧及发送类型。
# - ZCAN_Receive_Data / ZCAN_ReceiveFD_Data：接收帧及设备时间戳。
#
# 重要 SDK 函数：
# - ZCAN_OpenDevice() / ZCAN_CloseDevice()：打开或关闭适配器设备。
# - ZCAN_SetAbitBaud() / ZCAN_SetDbitBaud() / ZCAN_SetCANFDStandard()：
#   设置仲裁域、数据域波特率及 CANFD 标准模式。
# - ZCAN_InitCAN() / ZCAN_StartCAN() / ZCAN_ResetCAN()：初始化、启动或复位通道。
# - ZCAN_Transmit() / ZCAN_TransmitFD()：发送经典 CAN 或 CANFD 测试帧。
# - ZCAN_GetReceiveNum() / ZCAN_Receive() / ZCAN_ReceiveFD()：查询待接收数量，
#   并读取对应类型的报文。
# - ZCAN_ClearFilter() / ZCAN_SetFilterMode() / ZCAN_SetFilterStartID() /
#   ZCAN_SetFilterEndID() / ZCAN_AckFilter()：清理、设置并提交 ID 滤波配置。
#
# DLL 从本文件同目录加载；运行演示会发送测试帧，需要按厂商说明连接通道。

#
#python3.8.8 64位（python 32位要用32位的DLL）
#
# V2.0  -- add CAN frame send and recv. add close dev. add filter.
#
from ctypes import *
from pathlib import Path

# ======================== 常量定义 ========================
VCI_USBCAN2 = 41               # 设备类型号，USBCAN-2E-U / USBCANFD-2E-U
STATUS_OK = 1                  # 函数执行成功返回值
INVALID_DEVICE_HANDLE  = 0     # 无效的设备句柄，ZCAN_OpenDevice 失败时返回
INVALID_CHANNEL_HANDLE = 0     # 无效的通道句柄，ZCAN_InitCAN 失败时返回
TYPE_CAN = 0                   # CAN 帧类型（经典CAN，数据长度最多8字节）
TYPE_CANFD = 1                 # CANFD 帧类型（支持更长数据，最多64字节）

# ======================== 旧版结构体（兼容V1接口） ========================

class VCI_INIT_CONFIG(Structure):
    """旧版CAN初始化配置结构体，包含验收滤波和波特率设置"""
    _fields_ = [("AccCode", c_uint),      # 验收码，用于滤波匹配
                ("AccMask", c_uint),       # 验收屏蔽码，决定哪些位参与滤波
                ("Reserved", c_uint),      # 保留字段
                ("Filter", c_ubyte),       # 滤波方式：0=双滤波，1=单滤波
                ("Timing0", c_ubyte),      # 波特率定时器0
                ("Timing1", c_ubyte),      # 波特率定时器1
                ("Mode", c_ubyte)          # 工作模式：0=正常，1=仅监听，2=自发自收
                ]

class VCI_CAN_OBJ(Structure):
    """旧版CAN帧对象结构体，用于收发经典CAN帧"""
    _fields_ = [("ID", c_uint),           # 帧ID
                ("TimeStamp", c_uint),     # 时间戳（设备接收到帧的时间）
                ("TimeFlag", c_ubyte),     # 时间戳有效标志：0=无效，1=有效
                ("SendType", c_ubyte),     # 发送类型：0=正常发送，1=单次发送，2=自发自收，3=单次自发自收
                ("RemoteFlag", c_ubyte),   # 远程帧标志：0=数据帧，1=远程帧
                ("ExternFlag", c_ubyte),   # 扩展帧标志：0=标准帧（11位ID），1=扩展帧（29位ID）
                ("DataLen", c_ubyte),      # 数据长度（0~8）
                ("Data", c_ubyte*8),       # 数据缓冲区，最多8字节
                ("Reserved", c_ubyte*3)    # 保留字段
                ] 
 
# ======================== 新版V2结构体 ========================

class _ZCAN_CHANNEL_CAN_INIT_CONFIG(Structure):
    """经典CAN通道初始化配置"""
    _fields_ = [("acc_code", c_uint),     # 验收码
                ("acc_mask", c_uint),      # 验收屏蔽码
                ("reserved", c_uint),      # 保留字段
                ("filter",   c_ubyte),     # 滤波方式
                ("timing0",  c_ubyte),     # 波特率定时器0
                ("timing1",  c_ubyte),     # 波特率定时器1
                ("mode",     c_ubyte)]     # 工作模式

class _ZCAN_CHANNEL_CANFD_INIT_CONFIG(Structure):
    """CANFD通道初始化配置"""
    _fields_ = [("acc_code",     c_uint), # 验收码
                ("acc_mask",     c_uint),  # 验收屏蔽码
                ("abit_timing",  c_uint), # 仲裁域波特率参数
                ("dbit_timing",  c_uint), # 数据域波特率参数
                ("brp",          c_uint), # 波特率预分频值
                ("filter",       c_ubyte),# 滤波方式
                ("mode",         c_ubyte),# 工作模式
                ("pad",          c_ushort),# 对齐填充
                ("reserved",     c_uint)] # 保留字段

class _ZCAN_CHANNEL_INIT_CONFIG(Union):
    """通道初始化配置联合体，根据CAN/CANFD类型选择对应配置"""
    _fields_ = [("can", _ZCAN_CHANNEL_CAN_INIT_CONFIG), ("canfd", _ZCAN_CHANNEL_CANFD_INIT_CONFIG)]

class ZCAN_CHANNEL_INIT_CONFIG(Structure):
    """通道初始化配置，包含CAN类型和对应的配置参数"""
    _fields_ = [("can_type", c_uint),                  # CAN类型：TYPE_CAN 或 TYPE_CANFD
                ("config", _ZCAN_CHANNEL_INIT_CONFIG)]  # 具体配置（CAN或CANFD）
				
class ZCAN_CAN_FRAME(Structure):
    """经典CAN帧结构体，数据长度最多8字节"""
    _fields_ = [("can_id",  c_uint, 29),  # 帧ID，29位（支持扩展帧29位ID）
                ("err",     c_uint, 1),    # 错误帧标志：1=错误帧
                ("rtr",     c_uint, 1),    # 远程帧标志：0=数据帧，1=远程帧
                ("eff",     c_uint, 1),    # 扩展帧标志：0=标准帧（11位ID），1=扩展帧（29位ID）
                ("can_dlc", c_ubyte),      # 数据长度代码（0~8）
                ("__pad",   c_ubyte),      # 对齐填充
                ("__res0",  c_ubyte),      # 保留
                ("__res1",  c_ubyte),      # 保留
                ("data",    c_ubyte * 8)]  # 数据缓冲区，最多8字节

class ZCAN_CANFD_FRAME(Structure):
    """CANFD帧结构体，支持更长数据（最多64字节）和波特率切换"""
    _fields_ = [("can_id", c_uint, 29),   # 帧ID，29位
                ("err",    c_uint, 1),     # 错误帧标志
                ("rtr",    c_uint, 1),     # 远程帧标志（CANFD中通常为0）
                ("eff",    c_uint, 1),     # 扩展帧标志
                ("len",    c_ubyte),       # 数据长度（0~64）
                ("brs",    c_ubyte, 1),    # 波特率切换标志：1=数据域使用更高波特率
                ("esi",    c_ubyte, 1),    # 错误状态指示：1=节点处于错误被动状态
                ("__res",  c_ubyte, 6),    # 保留位
                ("__res0", c_ubyte),       # 保留
                ("__res1", c_ubyte),       # 保留
                ("data",   c_ubyte * 64)]  # 数据缓冲区，最多64字节

				
class ZCAN_Transmit_Data(Structure):
    """经典CAN发送数据，包含CAN帧和发送类型"""
    _fields_ = [("frame", ZCAN_CAN_FRAME),       # CAN帧数据
                ("transmit_type", c_uint)]        # 发送类型：0=正常，1=单次，2=自发自收，3=单次自发自收

class ZCAN_Receive_Data(Structure):
    """经典CAN接收数据，包含CAN帧和时间戳"""
    _fields_  = [("frame", ZCAN_CAN_FRAME),       # 接收到的CAN帧
                 ("timestamp", c_ulonglong)]       # 接收时间戳（微秒）

class ZCAN_TransmitFD_Data(Structure):
    """CANFD发送数据，包含CANFD帧和发送类型"""
    _fields_ = [("frame", ZCAN_CANFD_FRAME),      # CANFD帧数据
                ("transmit_type", c_uint)]         # 发送类型：0=正常，1=单次，2=自发自收，3=单次自发自收

class ZCAN_ReceiveFD_Data(Structure):
    """CANFD接收数据，包含CANFD帧和时间戳"""
    _fields_ = [("frame", ZCAN_CANFD_FRAME),      # 接收到的CANFD帧
                ("timestamp", c_ulonglong)]        # 接收时间戳（微秒）

	
# ======================== 加载DLL ========================
# Windows下加载64位DLL（需将DLL放到脚本同目录下）
CanDLLName = str(Path(__file__).resolve().parent / 'ControlCANFD.dll')
canDLL = windll.LoadLibrary(CanDLLName)
#Linux系统下使用下面语句，编译命令：python3 cxcanfd.py
#canDLL = cdll.LoadLibrary('./libcontrolcanfd.so')

print('########################################################')
print('## Chuang Xin USBCANFD python(x64) test program V2.0 ###')
print('########################################################')
print(CanDLLName)


# ======================== 设置DLL函数的参数和返回值类型 ========================
# 必须在使用前声明，否则ctypes默认按int处理，64位下会导致指针截断
canDLL.ZCAN_OpenDevice.restype = c_void_p                # 返回设备句柄（指针）
canDLL.ZCAN_SetAbitBaud.argtypes = (c_void_p, c_ulong, c_ulong)      # (设备句柄, 通道号, 波特率)
canDLL.ZCAN_SetDbitBaud.argtypes = (c_void_p, c_ulong, c_ulong)      # (设备句柄, 通道号, 波特率)
canDLL.ZCAN_SetCANFDStandard.argtypes = (c_void_p, c_ulong, c_ulong) # (设备句柄, 通道号, 标准:0=ISO,1=non-ISO)
canDLL.ZCAN_InitCAN.argtypes = (c_void_p, c_ulong, c_void_p)         # (设备句柄, 通道号, 配置指针)
canDLL.ZCAN_InitCAN.restype = c_void_p                                # 返回通道句柄（指针）
canDLL.ZCAN_StartCAN.argtypes = (c_void_p,)                           # (通道句柄)
canDLL.ZCAN_Transmit.argtypes = (c_void_p, c_void_p, c_ulong)        # (通道句柄, 发送缓冲区指针, 发送帧数)
canDLL.ZCAN_TransmitFD.argtypes = (c_void_p, c_void_p, c_ulong)      # (通道句柄, 发送缓冲区指针, 发送帧数)
canDLL.ZCAN_GetReceiveNum.argtypes = (c_void_p, c_ulong)              # (通道句柄, 帧类型)
canDLL.ZCAN_Receive.argtypes = (c_void_p, c_void_p, c_ulong, c_long) # (通道句柄, 接收缓冲区指针, 缓冲区大小, 超时ms)
canDLL.ZCAN_ReceiveFD.argtypes = (c_void_p, c_void_p, c_ulong, c_long) # (通道句柄, 接收缓冲区指针, 缓冲区大小, 超时ms)
canDLL.ZCAN_ResetCAN.argtypes = (c_void_p,)                           # (通道句柄)
canDLL.ZCAN_CloseDevice.argtypes = (c_void_p,)                        # (设备句柄)

# 滤波器相关函数
canDLL.ZCAN_ClearFilter.argtypes=(c_void_p,)                          # (通道句柄) 清除所有滤波规则
canDLL.ZCAN_AckFilter.argtypes=(c_void_p,)                            # (通道句柄) 确认并应用滤波规则
canDLL.ZCAN_SetFilterMode.argtypes=(c_void_p,c_ulong)                 # (通道句柄, 模式) 0=双滤波,1=单滤波
canDLL.ZCAN_SetFilterStartID.argtypes=(c_void_p,c_ulong)              # (通道句柄, 起始ID)
canDLL.ZCAN_SetFilterEndID.argtypes=(c_void_p,c_ulong)                # (通道句柄, 结束ID)

#打开设备 
m_dev = canDLL.ZCAN_OpenDevice(VCI_USBCAN2, 0, 0)
if m_dev == INVALID_DEVICE_HANDLE:
    print("Open Device failed!")
    exit(0)
print("Open Device OK, device handle:0x%x." %(m_dev))
 

 
#设置通道0 仲裁域波特率：1M, 数据域波特率：5M
ret = canDLL.ZCAN_SetAbitBaud(m_dev,0,1000000)
if ret != STATUS_OK:
	print("Set CAN0 abit:1M failed!")
	exit(0)
print("Set CAN0 abit:1M OK!");
ret = canDLL.ZCAN_SetDbitBaud(m_dev,0,4000000)
if ret != STATUS_OK:
	print("Set CAN0 dbit:5M failed!")
	exit(0)
print("Set CAN0 dbit:5M OK!");

#设置通道1 仲裁域波特率：1M, 数据域波特率：5M
ret = canDLL.ZCAN_SetAbitBaud(m_dev,1,1000000)
if ret != STATUS_OK:
	print("Set CAN1 abit:1M failed!")
	exit(0)
print("Set CAN1 abit:1M OK!");
ret = canDLL.ZCAN_SetDbitBaud(m_dev,1,4000000)
if ret != STATUS_OK:
	print("Set CAN1 dbit:5M failed!")
	exit(0)
print("Set CAN1 dbit:5M OK!");

#设置通道0,1 FDMode : ISO
ret = canDLL.ZCAN_SetCANFDStandard(m_dev,0,0)
if ret != STATUS_OK:
	print("Set CAN0 ISO mode failed!")
	exit(0)
print("Set CAN0 ISO mode OK!")
ret = canDLL.ZCAN_SetCANFDStandard(m_dev,1,0)
if ret != STATUS_OK:
	print("Set CAN1 ISO mode failed!")
	exit(0)
print("Set CAN1 ISO mode OK!")



#初始0通道
init_config = ZCAN_CHANNEL_INIT_CONFIG()
init_config.can_type = TYPE_CANFD
init_config.config.canfd.mode = 0
dev_ch1 = canDLL.ZCAN_InitCAN(m_dev, 0, byref(init_config))
if dev_ch1 == INVALID_CHANNEL_HANDLE:
    print("Init CAN0 failed!")
    exit(0)
print("Init CAN0 OK!")

#启动通道0
ret = canDLL.ZCAN_StartCAN(dev_ch1)
if ret != STATUS_OK:
    print("Start CAN0 failed!")
    exit(0)
print("Start CAN0 OK!")	

#初始1通道
dev_ch2 = canDLL.ZCAN_InitCAN(m_dev, 1, byref(init_config))
if dev_ch2 == INVALID_CHANNEL_HANDLE:
    print("Init CAN1 failed!")
    exit(0)
print("Init CAN1 OK!")


###################################################################
#    在 ZCAN_InitCAN 之后， ZCAN_StartCAN之前配置
#	设置通道1  滤波:只接收 扩展帧,ID范围 5~6
###################################################################
canDLL.ZCAN_ClearFilter(dev_ch2)
canDLL.ZCAN_SetFilterMode(dev_ch2,1)
canDLL.ZCAN_SetFilterStartID(dev_ch2,5)
canDLL.ZCAN_SetFilterEndID(dev_ch2,6)
canDLL.ZCAN_AckFilter(dev_ch2)

#启动通道1
ret = canDLL.ZCAN_StartCAN(dev_ch2)
if ret != STATUS_OK:
    print("Start CAN1 failed!")
    exit(0)
print("Start CAN1 OK!")	


#################################
### CANFD frame send&&recv 
#################################
#通道1发送数据
transmit_canfd_num = 10
canfd_msgs = (ZCAN_TransmitFD_Data * transmit_canfd_num)()
for i in range(transmit_canfd_num):
	canfd_msgs[i].transmit_type = 0 #0=正常发送，1=单次发送，2=自发自收，3=单次自发自收。
	canfd_msgs[i].frame.eff     = 1 #extern frame
	canfd_msgs[i].frame.rtr     = 0 #remote frame
	canfd_msgs[i].frame.brs     = 1 #BRS 
	canfd_msgs[i].frame.can_id  = i
	canfd_msgs[i].frame.len     = 16
	for j in range(canfd_msgs[i].frame.len):
		canfd_msgs[i].frame.data[j] = j
ret = canDLL.ZCAN_TransmitFD(dev_ch1, canfd_msgs, transmit_canfd_num)
print("\r\n CAN0 Tranmit CANFD Num: %d." % ret)
 

#通道2接收数据
#Receive Messages
ret = canDLL.ZCAN_GetReceiveNum(dev_ch2, TYPE_CANFD)
#print(ret)
while ret <= 0:#如果没有接收到数据，一直循环查询接收。
        ret = canDLL.ZCAN_GetReceiveNum(dev_ch2, TYPE_CANFD)
if ret > 0:#接收到 ret 帧数据
	rcv_canfd_msgs = (ZCAN_ReceiveFD_Data * ret)()
	num = canDLL.ZCAN_ReceiveFD(dev_ch2, byref(rcv_canfd_msgs), ret, -1)
	print("CAN1 Received CANFD NUM: %d." % num)
	for i in range(num):
	    print("[%d]:ts:%d, id:%d, len:%d, eff:%d, rtr:%d, esi:%d, brs: %d, data:%s" %(
                        i, rcv_canfd_msgs[i].timestamp, rcv_canfd_msgs[i].frame.can_id, rcv_canfd_msgs[i].frame.len,
                        rcv_canfd_msgs[i].frame.eff, rcv_canfd_msgs[i].frame.rtr, 
                        rcv_canfd_msgs[i].frame.esi, rcv_canfd_msgs[i].frame.brs,
                        ''.join(str(rcv_canfd_msgs[i].frame.data[j]) + ' ' for j in range(rcv_canfd_msgs[i].frame.len))))

#################################
### CAN frame send&&recv
#################################
#通道1发送数据
transmit_can_num = 10
can_msgs = (ZCAN_Transmit_Data * transmit_can_num)()
for i in range(transmit_can_num):
	can_msgs[i].transmit_type = 0 #0=正常发送，1=单次发送，2=自发自收，3=单次自发自收。
	can_msgs[i].frame.eff     = 1 #extern frame
	can_msgs[i].frame.rtr     = 0 #remote frame
	#can_msgs[i].frame.brs     = 1 #BRS 
	can_msgs[i].frame.can_id  = i
	can_msgs[i].frame.can_dlc = 8
	for j in range(can_msgs[i].frame.can_dlc):
		can_msgs[i].frame.data[j] = j
ret = canDLL.ZCAN_Transmit(dev_ch1, can_msgs, transmit_can_num)
print("\r\n CAN0 Tranmit CAN Num: %d." % ret)
 

#通道2接收数据
#Receive Messages
ret = canDLL.ZCAN_GetReceiveNum(dev_ch2, TYPE_CAN)
#print(ret)
while ret <= 0:#如果没有接收到数据，一直循环查询接收。
        ret = canDLL.ZCAN_GetReceiveNum(dev_ch2, TYPE_CAN)
if ret > 0:#接收到 ret 帧数据
	rcv_can_msgs = (ZCAN_Receive_Data * ret)()
	num = canDLL.ZCAN_Receive(dev_ch2, byref(rcv_can_msgs), ret, -1)
	print("CAN1 Received CAN NUM: %d." % num)
	for i in range(num):
	    print("[%d]:ts:%d, id:%d, len:%d, eff:%d, rtr:%d, data:%s" %(
                        i, rcv_can_msgs[i].timestamp, rcv_can_msgs[i].frame.can_id, rcv_can_msgs[i].frame.can_dlc,
                        rcv_can_msgs[i].frame.eff, rcv_can_msgs[i].frame.rtr,                         
                        ''.join(str(rcv_can_msgs[i].frame.data[j]) + ' ' for j in range(rcv_can_msgs[i].frame.can_dlc))))


#关闭
ret = canDLL.ZCAN_ResetCAN(dev_ch1)
if ret != STATUS_OK:
    print("Close CAN0 failed!")
    exit(0)
print("Close CAN0 OK!")	

ret = canDLL.ZCAN_ResetCAN(dev_ch2)
if ret != STATUS_OK:
    print("Close CAN1 failed!")
    exit(0)
print("Close CAN1 OK!")	

ret = canDLL.ZCAN_CloseDevice(m_dev) 
if ret != STATUS_OK:
    print("Close Device failed!")
    exit(0)
print("Close Device OK!")
