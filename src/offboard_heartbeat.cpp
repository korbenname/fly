#include <chrono>
#include <memory>
#include <optional>
#include <cmath>
#include <limits>
#include <px4_msgs/msg/trajectory_setpoint.hpp>







#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <cstdint>
#include <px4_msgs/msg/vehicle_status.hpp>


/*
namespace {

using Clock = std::chrono::steady_clock;
using LocalPosition = px4_msgs::msg::VehicleLocalPosition;
using TrajectorySetpoint = px4_msgs::msg::TrajectorySetpoint;

constexpr auto kPositionTimeout = std::chrono::seconds(1);
constexpr float kUnset = std::numeric_limits<float>::quiet_NaN();

    struct Position {
        float x;
        float y;
        float z;
    };
    class PositionHold{
        public:
            void update(const LocalPosition::ConstSharedPtr& msg)
        {
                const auto now = Clock::now();

        if (!msg->xy_valid || !msg->z_valid ||
            !std::isfinite(msg->x) || !std::isfinite(msg->y) ||
            !std::isfinite(msg->z)) {
            invalidate_target();
            latest_.reset();
            return;
        }
    */



    // 收包中断或本地坐标系发生变化时，旧目标失效。
/*
   if (target_ &&  // 1. 前提：只有在“已经锁存了保持目标”之后，才需要检查旧目标有没有失效
            (!has_fresh_position(now) ||  // 2. 情况一：上一帧有效位置缺失，或已经断流超过 1 秒（短路保护：一旦为真，后面不会再访问空指针 latest_）
             msg->xy_reset_counter != latest_->xy_reset_counter ||  // 3. 情况二：PX4 水平定位重置计数变了（说明 EKF2 的 X/Y 估计发生了重置或跳变）
             msg->z_reset_counter != latest_->z_reset_counter ||    // 4. 情况三：PX4 高度定位重置计数变了（说明 EKF2 的 Z 高度参考发生了重置或跳变）
             msg->ref_timestamp != latest_->ref_timestamp)) {       // 5. 情况四：本地坐标原点的参考时间戳变了（说明飞控重新锚定了整个本地坐标系）
            invalidate_target(); } // 6. 只要满足上面任意一种情况，立刻作废旧目标并置位 restart_required_，防止按旧坐标在“新地图”上乱冲
             

        latest_ = msg;
        received_at_ = now;

    }
            const Position* target_for_publish(){   // 返回指向固定目标的只读指针；如果当前不能发控，就返回 nullptr（空指针）

                if (!has_fresh_position(Clock::now())) {  // 1. 安检一：检查最新坐标是否存在，且距离收包未超过 1 秒
                    invalidate_target();                  //    不新鲜/断流了：若之前已锁存过目标，立刻作废并拉起 restart_required_
                    return nullptr;                       //    交出空指针，通知外面的 10Hz 定时器停发
    }
                if (restart_required_) {                  // 2. 安检二：检查一次性保险丝有没有熔断
                    return nullptr;                       //    只要中途出过一次故障，就彻底停工，绝不往下走重新锁存
    }

                if (!target_) {                           // 3. 首次锁存：只有 target_ 盒子还是空的（第一次跑通安检）才会进来
                    Position point{};                     //    建一个干净的临时坐标点（{} 会把成员初始化清零）
                    point.x = latest_->x;                 //    把此刻飞控报来的实时北向坐标抄进去
                    point.y = latest_->y;                 //    抄入实时东向坐标
                    point.z = latest_->z;                 //    抄入实时地向坐标
                    target_ = point;                      //    放进 target_ 盒子锁死！下次再来时 target_ 非空，这个 if 就不会再进了
    }
        
                return &*target_;                        // 4. 返回指向 target_ 盒子里坐标的只读指针（&* 是智能指针的取地址技巧）
       
            }
    void log(const rclcpp::Logger& logger) const{ // 1. 传入 ROS 2 日志器用来打印；末尾的 const 表示“本函数只读不改”，不会改动类里任何状态        

    const bool fresh = has_fresh_position(Clock::now());  // 2. 先查一遍：当前内存里的最新位置存在、且距收包不到 1 秒吗？
    const bool locked = fresh && target_.has_value();     // 3. 只有“最新位置新鲜”并且“target_ 盒子里有值”同时满足，才对外汇报“已锁存”

    Position current{kUnset, kUnset, kUnset};  // 4. 先给待打印的当前坐标填上三个 NaN 作为默认值（万一没新鲜数据，就老老实实打印 nan）
    if (fresh) {                               // 5. 只有在 fresh 为真时才去读 latest_（因为 fresh 为真保证了 latest_ 绝不是空指针）
        current.x = latest_->x;                // 6. 用飞控最新发来的北向坐标覆盖默认值
        current.y = latest_->y;                // 7. 用东向坐标覆盖默认值
        current.z = latest_->z;                // 8. 用地向坐标覆盖默认值
        } 
                                                 }
    const Position target = locked ? *target_ : Position{kUnset, kUnset, kUnset};                                          

    RCLCPP_INFO(logger,  // 1. ROS 2 的普通级别（INFO）日志打印宏，通过传入的 logger 把内容打到终端
                    "current=(%.3f, %.3f, %.3f) m locked=%s "           // 2. 第一行模板：%.3f 表示保留3位小数，%s 表示填入一段文字（末尾留了空格衔接下一行）
                    "target=(%.3f, %.3f, %.3f) m restart_required=%s",  // 3. 第二行模板：C++ 会自动把这两段紧挨着的双引号字符串拼成同一行
                    current.x, current.y, current.z,                    // 4. 按顺序填进前三个 %.3f（当前实时位置）
                    locked ? "true" : "false",                          // 5. 填进第一个 %s：如果 locked 为真就填 "true"，否则填 "false"
                    target.x, target.y, target.z,                       // 6. 按顺序填进后三个 %.3f（锁存后的固定目标）
                    restart_required_ ? "true" : "false");              // 7. 填进第二个 %s：如果故障保险丝熔断就填 "true"，否则填 "false"
    
    private:  // 私有区域：只允许 PositionHold 自己内部调用，防止外面的 main() 不小心改乱状态
        bool has_fresh_position(Clock::time_point now) const  // 1. 内部小助手：判断当前实时位置是否“存在且未过期”（const 表示只看不改）
        {
            return latest_ && now - received_at_ < kPositionTimeout;  // 2. 同时满足“指针非空”且“距收包不足 1 秒”才返回 true（&& 带短路保护）
        }
        void invalitate_target(){
            if (target_) {
            target_.reset();   // 清空失效的旧目标
            ++reset_count_;    // 仅计数记录，不锁死，等位置恢复后自动重锁当前点
                          }
        }
        LocalPosition::ConstSharedPtr latest_;
        Clock::time_point received_at_{};
        std::optional<Position> target_;
        int reset_count_ = 0;  // 替换原来的 restart_required_
    };


}  // namespace
*/


int main(int argc, char *argv[])
{   
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("offboard_heartbeat");


    struct LocalPositionSample {  // 1. 定义一个小打包盒结构体，专门用来装“同一时刻的一组位置快照”
        float x;  // 2. 北向坐标（米）
        float y;  // 3. 东向坐标（米）
        float z;  // 4. 地向坐标（米，向下为正）
        std::chrono::steady_clock::time_point received_at;  // 5. 香橙派收到这帧数据时的单调秒表时间
    };
    std::optional<LocalPositionSample> latest_local_position;  // 6. 建一个“可能为空”的盒子，刚启动时默认为空（没有有效位置）

    auto local_position_subscription =  // 7. 用 auto 让编译器自动推导订阅器智能指针类型，并持有它防止失效
        node->create_subscription<px4_msgs::msg::VehicleLocalPosition>(  // 8. 在 node 节点上订阅 PX4 本地位置话题
            "/fmu/out/vehicle_local_position",  // 9. 话题名（已在 fc01_reader 实机验通）
            rclcpp::SensorDataQoS(),  // 10. 传感器 QoS（尽力传输、不重传，兼容 PX4 串口链路）
            [&latest_local_position](  // 11. 匿名回调函数；& 表示“按引用捕获”，允许回调直接改写外面的 latest_local_position 盒子
                px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {  // 12. 收到一帧只读的位置消息指针 msg
                            if (!msg->xy_valid || !msg->z_valid ||              // 1. 只要水平或高度定位绿灯任意一盏熄灭
                                !std::isfinite(msg->x) || !std::isfinite(msg->y) ||  // 2. 或者 x、y 出现了 NaN（非数字）/ Inf（无穷大）坏数
                                !std::isfinite(msg->z)) {                       // 3. 或者 z 出现了 NaN / Inf 坏数，就进大括号清空 latest_local_position 并退出                   
                                     latest_local_position.reset();  // 14. 立刻把盒子清空，绝不沿用上一帧旧坐标
                    return;  // 15. 结束本次回调
                }
                latest_local_position = LocalPositionSample{  // 16. 两盏绿灯全亮时，把最新坐标和当前收包时刻打包塞进盒子
                    msg->x,
                    msg->y,
                    msg->z,
                    std::chrono::steady_clock::now()
                };
            });

//
            std::optional<LocalPositionSample> hold_target;  // 1. 建一个“可能为空”的盒子，用来存锁存后的固定保持目标（刚启动默认为空）
            int reset_count = 0;                             // 2. 重置计数器：记录“已经锁存过的目标，中途因为断流/失效被清空”的次数
            constexpr float unset = std::numeric_limits<float>::quiet_NaN();  // 3. 编译期常量 NaN，用来明确告诉 PX4“这个字段我留空不管”

            const auto position_is_fresh = [&latest_local_position]() {  // 4. 定义一个只读小工具函数（lambda），按引用(&)盯着外面的 latest_local_position
        return latest_local_position.has_value() &&              // 5. 条件一：盒子里确实装着有效位置（&& 短路保护，为空时绝不执行下一行）
               std::chrono::steady_clock::now() -                // 6. 条件二：用现在的单调秒表时间
                       latest_local_position->received_at <      // 7. 减去这帧数据的收包时刻
                   std::chrono::seconds(1);                      // 8. 耗时严格小于 1 秒才算“新鲜”，否则返回 false（过期）
    };

        auto heartbeat_publisher =                                   // 9. 创建 Offboard 控制模式心跳发布器（auto 自动推导智能指针类型）
        node->create_publisher<px4_msgs::msg::OffboardControlMode>(  // 10. 指定发送的消息类型为 OffboardControlMode
            "/fmu/in/offboard_control_mode", 10);                // 11. 绑定 PX4 心跳输入话题，发送队列最多缓存 10 帧

        auto setpoint_publisher =                                    // 12. 创建轨迹目标点发布器
        node->create_publisher<px4_msgs::msg::TrajectorySetpoint>(   // 13. 指定发送的消息类型为 TrajectorySetpoint
            "/fmu/in/trajectory_setpoint", 10);                  // 14. 绑定 PX4 目标点输入话题，发送队列最多缓存 10 帧

        auto timer = node->create_wall_timer(                        // 15. 创建控制主循环定时器（用系统挂钟计时）
        std::chrono::milliseconds(100),                          // 16. 触发周期 100 毫秒，即固定 10Hz 发送频率
        [node, heartbeat_publisher, setpoint_publisher, position_is_fresh,  // 17. 按值捕获：节点指针、两个发布器指针、小工具函数（都是轻量拷贝）
         &latest_local_position, &hold_target, &reset_count, unset]() {     // 18. 按引用(&)捕获：3个需要实时读写的共享状态；按值捕获常量 unset
            if (!position_is_fresh()) {                          // 19. 发包前先做保质期安检：如果没位置，或超过 1 秒没收到新位置
                if (hold_target) {                               // 20. 只有在“之前已经锁存过目标”的前提下才算一次重置
                    hold_target.reset();                         // 21. 清空旧的锁存目标，绝不拿过期目标继续指挥飞控
                    ++reset_count;                               // 22. 重置次数加 1，留痕方便排查（但不锁死节点）
                }
                return;                                          // 23. 提前退出本次回调：既不发目标也不发心跳，安全停发
            }

            // 初次收到有效位置，或定位恢复后，锁存一次当前位置。
            if (!hold_target) {                                  // 24. 如果目标盒子目前是空的（刚启动首次有效，或断流恢复后的第一拍）
                hold_target = latest_local_position;             // 25. 把此刻的最新坐标完整抄进 hold_target 锁存（后续每拍不再改写）
            }

            px4_msgs::msg::OffboardControlMode heartbeat{};      // 26. 新建心跳消息并值初始化清零（所有控制开关默认全为 false）
            heartbeat.timestamp = node->get_clock()->now().nanoseconds() / 1000;  // 27. 取当前时间，把 ROS 2 纳秒除以 1000 转成 PX4 要求的微秒
            heartbeat.position = true;                           // 28. 只打开“位置控制”开关，其余速度/加速度/姿态开关保持 false

            px4_msgs::msg::TrajectorySetpoint setpoint{};        // 29. 新建目标点消息并值初始化清零
            setpoint.timestamp = heartbeat.timestamp;            // 30. 复用同一微秒时间戳，让目标点和心跳时间完全对齐
            setpoint.position[0] = hold_target->x;               // 31. 填入锁存目标的北向坐标（NED 的 N，米）
            setpoint.position[1] = hold_target->y;               // 32. 填入锁存目标的东向坐标（NED 的 E，米）
            setpoint.position[2] = hold_target->z;               // 33. 填入锁存目标的地向坐标（NED 的

            // 这次只指定位置，其余字段用 NaN 表示未指定。
            setpoint.velocity.fill(unset);                       // 34. 速度数组 [vx, vy, vz] 全填 NaN（告诉 PX4 不指定期望速度）
            setpoint.acceleration.fill(unset);                   // 35. 加速度数组 [ax, ay, az] 全填 NaN
            setpoint.jerk.fill(unset);                           // 36. 加加速度数组 [jx, jy, jz] 全填 NaN
            setpoint.yaw = unset;                                // 37. 航向角填 NaN（保持当前机头朝向，不强行拧向正北 0 度）
            setpoint.yawspeed = unset;                           // 38. 航向角速度填 NaN

            setpoint_publisher->publish(setpoint);               // 39. 先往飞控发出三维固定位置目标
            heartbeat_publisher->publish(heartbeat);             // 40. 紧接着发出 Offboard 心跳包
        });

        auto log_timer = node->create_wall_timer(                    // 41. 创建状态播报定时器
        std::chrono::seconds(1),                                 // 42. 每隔 1 秒打印一次，避免 10Hz 刷屏看不清
        [node, position_is_fresh, &latest_local_position, &hold_target,  // 43. 捕获节点指针、保鲜检查工具、以及三个共享状态的引用
         &reset_count, unset]() {                                // 44. 顺手按值捕获 NaN 常量 unset
            const LocalPositionSample unavailable{unset, unset, unset, {}};  // 45. 造一个全填 NaN 的“替身空样本”，用于没数据时占位打印 nan
            const auto& current =                                // 46. 用常引用绑定要打印的当前位置（不额外拷贝整个结构体）
                position_is_fresh() ? *latest_local_position : unavailable;  // 47. 数据新鲜就拆盒取最新坐标，过期/为空就借用替身打印 nan
            const auto& target = hold_target ? *hold_target : unavailable;   // 48. 目标已锁存就拆盒取固定目标，未锁存就借用替身打印 nan

            RCLCPP_INFO(                                         // 49. 输出一行 INFO 级别终端日志
                node->get_logger(),                              // 50. 指定使用本节点的日志器
                "current=(%.3f, %.3f, %.3f) m locked=%s "        // 51. 模板前半段：保留 3 位小数打印当前坐标，%s 打印锁存状态
                "target=(%.3f, %.3f, %.3f) m resets=%d",         // 52. 模板后半段（自动与上行拼接）：打印目标坐标与整数重置次数
                current.x, current.y, current.z,                 // 53. 填入前三个 %.3f（当前实时位置）
                hold_target ? "true" : "false",                  // 54. 填入 %s：hold_target 有值印 "true"，为空印 "false"
                target.x, target.y, target.z, reset_count);      // 55. 填入后三个 %.3f（锁存目标）和最后的 %d（重置次数）
        });








/*
auto publisher = node->create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);

        auto timer = node->create_wall_timer(
        std::chrono::milliseconds(100),
        [node, publisher]() {
            px4_msgs::msg::OffboardControlMode msg{};
            msg.timestamp = node->get_clock()->now().nanoseconds() / 1000;
            msg.position = true;
            publisher->publish(msg);
        });
*/


   rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
