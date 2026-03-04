# 飞镖自瞄

## 要求

### 使用c++/ros2进行代码编写

#### 包名：yq_dart_aim

### image_process函数：将相机图像rgb，使用hsv，高hsv低hsv两个值进行二值化后进行绿色轮廓中心获取

### 使用ros2参数服务器，可以动态改变hsv高低阈值的参数

### 将绿色轮廓中心与图像中心点做差

### 做差的图像中心可以通过offset_x和offset_y进行调节，同时offset_x和offset_y也可以通过参数服务器动态调节

### 将通过offset后的中心点使用蓝色圆显示

### send_uart函数：将解析出来的offset_x通过串口115200发布

### 串口协议为：包头 0xAA;
数据：
typedef struct {
    float err_of_pix;
    float keep_1;
    float keep_2;
    float keep_3;
} Dart_aim_Packet;
包尾 0x55;


### 可以通过yaml文件配置初始化参数,并且都可以通过参数服务器修改：
h_max,s_max,v_max,h_min,s_min,v_min
offset_x,offset_y,bound_rate,usart_port

### 发布/dart_debug主题，将offset_x,offset_y发布出去

