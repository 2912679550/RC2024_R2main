# 测试OPENVINO可用的设备，如CPU、GPU
import openvino as ov
core = ov.Core()
devices = core.available_devices
 
for device in devices:
    device_name = core.get_property(device, "FULL_DEVICE_NAME")
    print(f"{device}: {device_name}")
