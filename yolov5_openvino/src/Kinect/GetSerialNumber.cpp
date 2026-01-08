#include <k4a/k4a.hpp>
#include <k4a/k4a.h>
#include <k4arecord/playback.hpp>
#include <k4arecord/record.hpp>
using namespace k4a;


int main(){
    char *serial_number = NULL;
    size_t serial_number_length = 0;
    int index = 1;
    int device_count = k4a_device_get_installed_count();
    printf("Found %d connected devices:\n", device_count);
    // for (int index = 0; index < device_count; index++)
    // {
    //     k4a_device_t device = NULL;
    //     if (K4A_RESULT_SUCCEEDED != k4a_device_open(index, &device))
    //     {
    //         printf("%d: Failed to open device\n", index);
    //         continue;
    //     }
    // }
    // return 0;
    
    // 打开设备  只能链接一个设备
    k4a_device_t device = NULL;
    if (K4A_RESULT_SUCCEEDED != k4a_device_open(index, &device))
    {
        printf("%d: Failed to open device\n", index);
        return 0;
    }


    if (K4A_BUFFER_RESULT_TOO_SMALL != k4a_device_get_serialnum(device, NULL, &serial_number_length))
    {
        printf("%d: Failed to get serial number length\n", index);
        k4a_device_close(device);
        device = NULL;
        return 0;
    }

    serial_number = static_cast<char*>(malloc(serial_number_length));

    if (serial_number == NULL)
    {
        printf("%d: Failed to allocate memory for serial number (%zu bytes)\n", index, serial_number_length);
        k4a_device_close(device);
        device = NULL;
        return 0;
    }

    if (K4A_BUFFER_RESULT_SUCCEEDED != k4a_device_get_serialnum(device, serial_number, &serial_number_length))
    {
        printf("%d: Failed to get serial number\n", index);
        free(serial_number);
        serial_number = NULL;
        k4a_device_close(device);
        device = NULL;
        return 0;
    }

    // 打印设备的串口号
    printf("%d: Device \"%s\"\n", index, serial_number);

}