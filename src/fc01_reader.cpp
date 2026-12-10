#include "fc01_reader.hpp"
#include <chrono>
#include <functional>




FC01Reader::FC01Reader():rclcpp::Node("fc01_reader")//初始化父类
{
    status_subscription_=//创建订阅器
    this->create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1",// 话题名
      rclcpp::SensorDataQoS(),      // QoS
    [this](px4_msgs::msg::VehicleStatus::SharedPtr msg)
        {
            status_callback(msg);//收到消息后调用的函数
        }
    );

    local_position_subscription_ =// 1. 把建好的“信号接收器”存进类成员变量里（防止函数一结束就被销毁失效）
        this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(// 2. 调用当前节点的订阅函数，并用 <...> 规定只接收 PX4 本地位置这一种消息格式
            "/fmu/out/vehicle_local_position",  // 3. 填写要收听的“广播频道名”（飞控发本地位置的话题）
          rclcpp::SensorDataQoS(),  // 4. 设置通信规则为“传感器模式”（尽力传输、不重传旧包，防串口堵车）
            [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {  // 5. 定义一个“匿名回调函数”：每收到一帧新消息（装在只读指针 msg 里），就自动执行大括号里的动作；[this] 允许里面修改当前类的变量
                local_position_ = msg;  // 6. 把最新收到的这帧位置数据存下来，覆盖掉上一帧旧数据
                local_position_received_at_ = std::chrono::steady_clock::now();  // 7. 顺手按下香橙派的单调秒表，记下“收到这帧数据的准确时刻”，方便后面判断有没有断线
            });  // 8. 回调函数和 create_subscription 函数调用到此结束


        // 创建定时器，每隔一秒执行一次状态显示

    status_timer_= this->create_wall_timer( // 1. 创建（或重置）节点的墙上时钟定时器，存进成员变量保持存活
        std::chrono::seconds(1),// 2. 设定闹钟周期：每隔 1 秒触发一次
            [this]() {print_status();  print_local_position();}// 4. 先打印飞控状态（armed 解锁状态、nav_state 模式号、failsafe 保护标志）// 5. 紧接着打印本地位置绿灯状态（xy_valid 水平有效、z_valid 高度有效）

    );


}

/*
void FC01Reader::status_callback(
    const px4_msgs::msg::VehicleStatus::SharedPtr msg){
    if (msg->arming_state ==
         px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED)
        {
        RCLCPP_INFO(this->get_logger(), "FC01: ARMED");
    }
    else if (msg->arming_state ==
    px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED)
        {
        RCLCPP_INFO(this->get_logger(), "FC01: DISARMED");

        }
        else
    {
        RCLCPP_WARN(this->get_logger(), "FC01: UNKNOWN ARMING STATE");
    }


    }
*/
void FC01Reader::status_callback(       /*这个函数的职责是“收到消息 → 把关键字段存下来”。*/
        const px4_msgs::msg::VehicleStatus::SharedPtr msg){

        state_.arming_state = msg->arming_state;//保存解锁状态

        state_.nav_state = msg->nav_state;//保存飞行模式

        state_.failsafe = msg->failsafe;//保存失效保护状态

        state_.timestamp = msg->timestamp;//保存 PX4 时间戳

        state_.last_received = std::chrono::steady_clock::now();//保存接收时间

        state_.received = true;//标记为已接收


        }


bool FC01Reader::is_status_fresh() const {
    if (!state_.received){

        return false;
    }
    const auto age = std::chrono::steady_clock::now() - state_.last_received;
    return age < std::chrono::seconds(1);
}

bool FC01Reader::is_armed() const
{
    return is_status_fresh() &&
           state_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
}

void FC01Reader::print_status() const
{
    if (!is_status_fresh()) {
        RCLCPP_WARN(this->get_logger(), "Waiting for fresh PX4 status");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "armed=%s nav_state=%u failsafe=%s",
                is_armed() ? "true" : "false",
                static_cast<unsigned>(state_.nav_state),
                state_.failsafe ? "true" : "false");
}


void FC01Reader::print_local_position() const  // 1. 定义打印本地位置的函数，末尾的 const 承诺“只读取不修改任何数据”
{
if (!local_position_ ||  // 2. 第一道检查：如果指针为空（一条消息都还没收到），直接判定为不新鲜；利用 || 的“短路特性”，前面成立就不会再算后面
        std::chrono::steady_clock::now() - local_position_received_at_ >=  // 3. 第二道检查：用香橙派现在的单调秒表减去上次收包时间，算出经过了多久
            std::chrono::seconds(1)) {  // 4. 如果间隔达到或超过 1 秒（说明串口断流或飞控停发了）
        RCLCPP_WARN(this->get_logger(), "Waiting for fresh PX4 local position");  // 5. 在终端打印黄色警告提示“正在等待新鲜的本地位置数据”
        return;  // 6. 提前结束函数！这一步极其关键，保证下面的代码绝对不会去读取空指针而导致程序崩溃
            }
RCLCPP_INFO(this->get_logger(),  //  调用 ROS 2 信息级日志接口，向终端屏幕输出一行正常信息
                "local_position xy_valid=%s z_valid=%s x=%.3f m y=%.3f m z=%.3f m",  //  格式模板：%s 填文字（true/false），%.3f 填浮点数并保留小数点后 3 位（精确到 1 毫米）
                local_position_->xy_valid ? "true" : "false",  //  读取水平定位绿灯（光流是否可信）：为真填 "true"，否则填 "false"
                local_position_->z_valid ? "true" : "false",   //  读取高度定位绿灯（测距/气压计是否可信）：为真填 "true"，否则填 "false"
                local_position_->x,  //  填入当前局部北向（North）位置坐标，单位：米
                local_position_->y,  //  填入当前局部东向（East）位置坐标，单位：米
                local_position_->z); //  填入当前局部地向（Down）位置坐标，单位：米（记住 NED 铁律：向下为正，飞机离地越高，这个数字越负）
}













