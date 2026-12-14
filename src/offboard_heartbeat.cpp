#include <chrono>
#include <memory>
#include <optional>
#include <cmath>
#include <limits>
#include <algorithm>






#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <cstdint>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <jikl_fc01_system/msg/vision_state.hpp>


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
        std::uint8_t xy_reset_counter;  // 水平定位重置计数（变化说明 EKF2 水平原点跳变）
        std::uint8_t z_reset_counter;   // 高度定位重置计数（变化说明 EKF2 高度参考跳变）
        std::uint64_t ref_timestamp;    // 本地坐标原点时间戳（变化说明坐标系重锚定）
        std::chrono::steady_clock::time_point received_at;  // 5. 香橙派收到这帧数据时的单调秒表时间

        float heading;                        // NED 航向（rad，正北为 0，顺时针为正）
        bool heading_good_for_control;        // PX4 判定该航向是否可用于控制
        std::uint8_t heading_reset_counter;   // 航向估计重置计数

    };
    std::optional<LocalPositionSample> latest_local_position;  // 6. 建一个“可能为空”的盒子，刚启动时默认为空（没有有效位置）

     std::optional<LocalPositionSample> hold_target;  
     int reset_count = 0; 
     const char* last_reset = "none";

     struct VisionSample {
    bool tracking;
    bool position_bit;
    bool position_finite;
    bool frame_ok;
    bool valid;

    double x;
    double y;
    double z;

    std::uint64_t sequence;
    std::int32_t stamp_sec;
    std::uint32_t stamp_nanosec;
    std::uint32_t reset_counter;
    std::chrono::steady_clock::time_point received_at;
};
std::optional<VisionSample> latest_vision;
    

//     std::optional<LocalPositionSample> hold_target;
//     int reset_count = 0;


    
    
    auto local_position_subscription =  // 7. 用 auto 让编译器自动推导订阅器智能指针类型，并持有它防止失效
        node->create_subscription<px4_msgs::msg::VehicleLocalPosition>(  // 8. 在 node 节点上订阅 PX4 本地位置话题
            "/fmu/out/vehicle_local_position",  // 9. 话题名（已在 fc01_reader 实机验通）
            rclcpp::SensorDataQoS(),  // 10. 传感器 QoS（尽力传输、不重传，兼容 PX4 串口链路）
            [&latest_local_position, &hold_target, &reset_count,&last_reset](  // 11. 匿名回调函数；& 表示“按引用捕获”，允许回调直接改写外面的 latest_local_position 盒子
                px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {  // 12. 收到一帧只读的位置消息指针 msg
                            if (!msg->xy_valid || !msg->z_valid ||              // 1. 只要水平或高度定位绿灯任意一盏熄灭
                                !std::isfinite(msg->x) || !std::isfinite(msg->y) ||  // 2. 或者 x、y 出现了 NaN（非数字）/ Inf（无穷大）坏数
                                !std::isfinite(msg->z)) {                       // 3. 或者 z 出现了 NaN / Inf 坏数，就进大括号清空 latest_local_position 并退出                   
                                     latest_local_position.reset();  // 14. 立刻把盒子清空，绝不沿用上一帧旧坐标
                                  
                                     if (hold_target) {
                                                    hold_target.reset();
                                                    ++reset_count;
                                                    last_reset = "invalid";
                                                      }

                                     return;  // 15. 结束本次回调
                }

        
                latest_local_position = LocalPositionSample{  // 16. 两盏绿灯全亮时，把最新坐标和当前收包时刻打包塞进盒子
                    msg->x,
                    msg->y,
                    msg->z,
                    msg->xy_reset_counter,
                    msg->z_reset_counter,
                    msg->ref_timestamp,
                    std::chrono::steady_clock::now(),
                    msg->heading,
                    msg->heading_good_for_control,
                    msg->heading_reset_counter
                };
            });


    auto vision_subscription =
    node->create_subscription<jikl_fc01_system::msg::VisionState>(
        "/fc01/vision/state",
        rclcpp::SensorDataQoS(),
        [&latest_vision](
            jikl_fc01_system::msg::VisionState::ConstSharedPtr msg) {
            const bool tracking = msg->tracking;
            const bool position_bit =
                (msg->valid_fields &
                 jikl_fc01_system::msg::VisionState::POSITION) != 0;
            const bool position_finite =
                std::isfinite(msg->position[0]) &&
                std::isfinite(msg->position[1]) &&
                std::isfinite(msg->position[2]);
            const bool frame_ok =
                msg->frame_id == "body_frd" &&
                msg->body_frame_id == "body_frd";
            const bool valid =
                tracking && position_bit && position_finite && frame_ok;

            const bool new_frame =
                !latest_vision.has_value() ||
                msg->sequence != latest_vision->sequence ||
                msg->stamp.sec != latest_vision->stamp_sec ||
                msg->stamp.nanosec != latest_vision->stamp_nanosec ||
                msg->reset_counter != latest_vision->reset_counter;
            if (!new_frame) {
                return;
            }

            latest_vision = VisionSample{
                tracking,
                position_bit,
                position_finite,
                frame_ok,
                valid,
                msg->position[0],
                msg->position[1],
                msg->position[2],
                msg->sequence,
                msg->stamp.sec,
                msg->stamp.nanosec,
                msg->reset_counter,
                std::chrono::steady_clock::now()
            };
        });
            




            constexpr float unset = std::numeric_limits<float>::quiet_NaN();  // 3. 编译期常量 NaN，用来明确告诉 PX4“这个字段我留空不管”

            enum class MissionState { ReadyWaitArm, Takeoff, Hover,Dash,PostHold};
            MissionState mission_state = MissionState::ReadyWaitArm;
            bool takeoff_completed = false;
            constexpr bool enable_vision_control = true;
///////////////////////////////////////////////////////////////////////////////////////////            
            constexpr float vision_deadband_m = 0.08f;
            constexpr float vision_max_step_xy_m = 0.1f;
            constexpr float vision_max_step_z_m = 0.05f;
            std::optional<std::uint8_t> vision_heading_reset;
            bool vision_active = false;
/////////////////////////////////////////////////////////////////////////////////////////// 

///////////////////////////////////////////////////////////////////////////新增冲刺功能2026年12月13日////////////////////////////////////
            constexpr float dash_trigger_x_m = 0.70f;
            constexpr float dash_trigger_yz_m = 0.22f;
            constexpr int dash_confirm_needed = 2;    // 连续 2 拍（0.2s）居中确认
            constexpr float dash_step_m = 0.08f;      // 每拍前推 0.08m（等效 0.8 m/s）
            constexpr int dash_max_ticks = 9;         // 顶 7 拍（0.7s，共 0.56m）

            int dash_confirm_ticks = 0;
            int dash_ticks = 0;
            float dash_dir_x = 0.0f;
            float dash_dir_y = 0.0f;
            float dash_lock_z = unset;
            const auto state_text = [](MissionState state) {
            switch (state) {
                case MissionState::ReadyWaitArm: return "ready_wait_arm";
                case MissionState::Takeoff:      return "takeoff";
                case MissionState::Hover:        return "hover";
                case MissionState::Dash:         return "dash";
                case MissionState::PostHold:     return "post_hold";
            }
            return "unknown";
                                                           };

        const auto change_state =
            [&mission_state, &hold_target, &reset_count, state_text, unset,
            logger = node->get_logger()](MissionState next, const char* reason) {
                if (mission_state == next) return;
                RCLCPP_INFO(
                    logger,
                    "[EVENT] %s -> %s reason=%s target=(%.3f, %.3f, %.3f) resets=%d",
                    state_text(mission_state), state_text(next), reason,
                    hold_target ? hold_target->x : unset,
                    hold_target ? hold_target->y : unset,
                    hold_target ? hold_target->z : unset,
                    reset_count);
                mission_state = next;
            };
///////////////////////////////////////////////////////////////////////////新增冲刺功能2026年12月13日////////////////////////////////////




            constexpr float standoff_m = 0.0f;//这个是离目标点的水平偏移量，正数表示在目标点前方停留，负数表示在目标点后方停留
            float takeoff_goal_z = unset;
            constexpr float takeoff_height_m = 1.5f;     // 起飞高度 1.5 米
            constexpr float climb_step_m = 0.08f;        // 每 100ms 抬升 0.08 米（名义 0.5 m/s）
            constexpr float arrival_tolerance_m = 0.15f; // 到高判定容差
            float takeoff_start_z = unset;
            float climbed_m = 0.0f;
            constexpr float max_z_lead_m = 1.0f;  // 目标高度最多超前机身 0.5 m


            const auto position_is_fresh = [&latest_local_position]() {  // 4. 定义一个只读小工具函数（lambda），按引用(&)盯着外面的 latest_local_position
        return latest_local_position.has_value() &&              // 5. 条件一：盒子里确实装着有效位置（&& 短路保护，为空时绝不执行下一行）
               std::chrono::steady_clock::now() -                // 6. 条件二：用现在的单调秒表时间
                       latest_local_position->received_at <      // 7. 减去这帧数据的收包时刻
                   std::chrono::seconds(1);                      // 8. 耗时严格小于 1 秒才算“新鲜”，否则返回 false（过期）
    };

            const auto vision_is_fresh = [&latest_vision]() {
    return latest_vision.has_value() &&
           std::chrono::steady_clock::now() - latest_vision->received_at <
               std::chrono::milliseconds(450);
    };

            struct VehicleStatusSample {  // 装飞控模式和解锁状态的快照
        std::uint8_t nav_state;     // 当前飞行模式（14 = Offboard）
        std::uint8_t arming_state;  // 解锁状态（常见 1 = 未解锁，2 = 已解锁）
        std::chrono::steady_clock::time_point received_at;
    };
    std::optional<VehicleStatusSample> latest_status;

    const auto status_is_fresh = [&latest_status]() {
        return latest_status.has_value() &&
               std::chrono::steady_clock::now() - latest_status->received_at <
                   std::chrono::seconds(3);  // 状态包频率较低，保鲜时间放宽到 3 秒
    };

    auto status_subscription =
        node->create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status_v1",  // 板上已验通的版本化话题名
            rclcpp::SensorDataQoS(),
            [status_is_fresh, &latest_status, &hold_target, &reset_count,&last_reset](
                px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) {
                if (!status_is_fresh() && hold_target) {
                    hold_target.reset();  // 状态超时后恢复，清锁并计一次重置
                    ++reset_count;
                    last_reset = "status_timeout";
                } else if (msg->nav_state !=
                           px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
                    hold_target.reset();  // 正常退出 Offboard，只清锁不计数
                }
                latest_status = VehicleStatusSample{
                    msg->nav_state,
                    msg->arming_state,
                    std::chrono::steady_clock::now()
                };
            });


        auto heartbeat_publisher =                                   // 9. 创建 Offboard 控制模式心跳发布器（auto 自动推导智能指针类型）
        node->create_publisher<px4_msgs::msg::OffboardControlMode>(  // 10. 指定发送的消息类型为 OffboardControlMode
            "/fmu/in/offboard_control_mode", 10);                // 11. 绑定 PX4 心跳输入话题，发送队列最多缓存 10 帧

        auto setpoint_publisher =                                    // 12. 创建轨迹目标点发布器
        node->create_publisher<px4_msgs::msg::TrajectorySetpoint>(   // 13. 指定发送的消息类型为 TrajectorySetpoint
            "/fmu/in/trajectory_setpoint", 10);                  // 14. 绑定 PX4 目标点输入话题，发送队列最多缓存 10 帧

        auto timer = node->create_wall_timer(                        // 15. 创建控制主循环定时器（用系统挂钟计时）
        std::chrono::milliseconds(100),                          // 16. 触发周期 100 毫秒，即固定 10Hz 发送频率
        [node, heartbeat_publisher, setpoint_publisher, position_is_fresh,
        status_is_fresh, vision_is_fresh, change_state, &latest_local_position,
        &latest_status, &hold_target, &reset_count, &last_reset, &mission_state,
        &takeoff_completed, &takeoff_start_z, &takeoff_goal_z, &climbed_m,
        &latest_vision, &vision_heading_reset, &vision_active,
        &dash_confirm_ticks, &dash_ticks, &dash_dir_x, &dash_dir_y, &dash_lock_z,
        enable_vision_control, standoff_m, vision_deadband_m,
        vision_max_step_xy_m, vision_max_step_z_m,
        dash_trigger_x_m, dash_trigger_yz_m, dash_confirm_needed, dash_step_m,
        dash_max_ticks, takeoff_height_m, climb_step_m, arrival_tolerance_m,
        max_z_lead_m, unset]() {
            vision_active = false;
//2026年12月13日wan22:24////////////////////////////////////////////////

            const bool status_fresh = status_is_fresh();
         const bool armed =
             status_fresh && latest_status->arming_state ==
                                 px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;

         // 只有真正上锁时，才把任务彻底复位回 ready_wait_arm
         if (status_fresh && !armed) {
             dash_confirm_ticks = 0;
             dash_ticks = 0;
             takeoff_completed = false;//直接影响飞机不能飞12月12日
             vision_heading_reset.reset();
             if (mission_state != MissionState::ReadyWaitArm) {
                 hold_target.reset();
                 takeoff_start_z = unset;
                 takeoff_goal_z = unset;
                 climbed_m = 0.0f;
                 change_state(MissionState::ReadyWaitArm, "disarmed");
             }
         }

        //2026年12月13日wan22:24////////////////////////////////////////////////

            if (!position_is_fresh()) {                          // 19. 发包前先做保质期安检：如果没位置，或超过 1 秒没收到新位置
                if (hold_target) {                               // 20. 只有在“之前已经锁存过目标”的前提下才算一次重置
                    hold_target.reset();                         // 21. 清空旧的锁存目标，绝不拿过期目标继续指挥飞控
                    ++reset_count;    
                    last_reset = "pos_timeout";              // 22. 重置次数加 1，留痕方便排查（但不锁死节点）
                }
                return;                                          // 23. 提前退出本次回调：既不发目标也不发心跳，安全停发
            }





            if (!status_fresh) {
                if (hold_target) {
                    hold_target.reset();
                    ++reset_count;
                    last_reset = "status_timeout";
                }
                return;  // 状态未知或超时 3 秒时停发心跳和目标，防止空中漂移
            }





    ////////////////////////////大胆改上/////////////////////////////////////////
////////////////////////////大胆改上/////////////////////////////////////////
const auto& current = *latest_local_position;
         const bool in_offboard =
             latest_status->nav_state ==
             px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;



/*         const bool armed =
             latest_status->arming_state ==
             px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;

         // 只有真正上锁时，才把任务彻底复位回 ready_wait_arm
                        if (!armed) {
                            dash_confirm_ticks = 0;
                            dash_ticks = 0;
                    takeoff_completed = false;//直接影响飞机不能飞12月12日
                     vision_heading_reset.reset();                }
         if (!armed && mission_state != MissionState::ReadyWaitArm) {
             hold_target.reset();
             takeoff_start_z = unset;
             takeoff_goal_z = unset;
             climbed_m = 0.0f;
             mission_state = MissionState::ReadyWaitArm;
         }*/



         LocalPositionSample target = current;
         if (!in_offboard) {
            dash_confirm_ticks = 0;
            dash_ticks = 0;

             hold_target.reset();
             vision_heading_reset.reset();
             // 空中已解锁状态下人工切出 Offboard，下次再切回只原地悬停，防二次起飞
             takeoff_completed = false;//上面那个注释很重要！！！！！！！！！！！！！！！
             if (armed && mission_state == MissionState::Takeoff) {
                change_state(MissionState::Hover, "offboard_exit_during_takeoff");
            }
         } else {
             const bool xy_changed =
                 hold_target &&
                 current.xy_reset_counter != hold_target->xy_reset_counter;
             const bool z_changed =
                 hold_target &&
                 current.z_reset_counter != hold_target->z_reset_counter;
             const bool ref_changed =
                 hold_target &&
                 current.ref_timestamp != hold_target->ref_timestamp;
             const bool reference_changed = xy_changed || z_changed || ref_changed;

             if (armed && mission_state == MissionState::ReadyWaitArm) {
                 // 1. 已解锁首次切进 Offboard：记录起点，开始爬升 1.5 m
                 hold_target = current;
                 takeoff_start_z = current.z;
                 takeoff_goal_z = current.z - takeoff_height_m;
                 climbed_m = 0.0f;
                change_state(MissionState::Takeoff, "takeoff_start");
                } else if (!hold_target || reference_changed) {
                vision_heading_reset.reset();
                 // 2. 重锁处理：区分“起飞途中正常离地重置”和“悬停/未解锁重锁”
                 if (reference_changed) {
                     ++reset_count;
                     last_reset = ref_changed ? "ref" : (z_changed ? "z" : "xy");
                 }

                 if (armed && mission_state == MissionState::Takeoff) {
                     const float prev_target_z = hold_target ? hold_target->z : current.z;
                     hold_target = current;
                     if (xy_changed && !z_changed && !ref_changed) {
                         // 仅水平 xy 重置：高度基准没变，直接延续原爬升进度
                         hold_target->z = prev_target_z;
                     } else {
                         // 高度 z/坐标系重置或瞬断恢复：扣除已爬高度，按剩余高度继续爬
                         const float remaining_m =
                             std::max(0.0f, takeoff_height_m - climbed_m);
                         takeoff_start_z = current.z + climbed_m;
                         takeoff_goal_z = current.z - remaining_m;
                     }
                 } else {
                     hold_target = current;
                     if (armed) {
                         if (mission_state == MissionState::Dash ||
                             mission_state == MissionState::PostHold) {
                             dash_confirm_ticks = 0;
                             dash_ticks = 0;
                             change_state(MissionState::PostHold, "dash_or_post_relock");
                         } else {
                             change_state(MissionState::Hover, "position_relock");
                         }
                     }
                 }
                }

             // 3. 爬升阶段：累计已爬高度，平滑抬升目标，并限制最多超前机身 0.5 m
             if (armed && mission_state == MissionState::Takeoff) {
                 const float current_climbed =
                     std::clamp(takeoff_start_z - current.z, 0.0f, takeoff_height_m);
                 climbed_m = std::max(climbed_m, current_climbed);

                 const float next_z =
                     std::max(takeoff_goal_z, hold_target->z - climb_step_m);
                 hold_target->z = std::max(next_z, current.z - max_z_lead_m);

                 if (hold_target->z <= takeoff_goal_z + 0.001f &&
                     std::fabs(current.z - takeoff_goal_z) <= arrival_tolerance_m) {
                    takeoff_completed = true;
                    change_state(MissionState::Hover, "takeoff_completed");                 }
             }

             // 4. 视觉位置闭环（只微调 hold_target，不改 yaw，无电子围栏）
             if (enable_vision_control && in_offboard && armed &&
                 mission_state == MissionState::Hover && takeoff_completed &&
                 hold_target.has_value()) {
                 const bool vision_ok =
                     vision_is_fresh() && latest_vision.has_value() &&
                     latest_vision->valid;
                 const bool heading_ok =
                     position_is_fresh() && std::isfinite(current.heading);

                 if (vision_ok && heading_ok) {
                     if (!vision_heading_reset.has_value() ||
                         *vision_heading_reset != current.heading_reset_counter) {
                         // 首次进入、重锁后或航向重置计数变化：本周期只登记，不更新
                         vision_heading_reset = current.heading_reset_counter;
                         dash_confirm_ticks = 0;
                     } else {
                         float dx = static_cast<float>(latest_vision->x) - standoff_m;
                         float dy = static_cast<float>(latest_vision->y);
                         float dz = static_cast<float>(latest_vision->z);
                         if (std::fabs(dx) < vision_deadband_m) dx = 0.0f;
                         if (std::fabs(dy) < vision_deadband_m) dy = 0.0f;
                         if (std::fabs(dz) < vision_deadband_m) dz = 0.0f;

                         if (dx != 0.0f || dy != 0.0f || dz != 0.0f) {
                             const float c = std::cos(current.heading);
                             const float s = std::sin(current.heading);
                             const float d_n = c * dx - s * dy;
                             const float d_e = s * dx + c * dy;
                             const float d_d = dz;

                             const float ex = (current.x + d_n) - hold_target->x;
                             const float ey = (current.y + d_e) - hold_target->y;
                             const float ez = (current.z + d_d) - hold_target->z;
                             const float xy = std::hypot(ex, ey);

                             if (std::isfinite(xy) && std::isfinite(ez)) {
                                 const float scale = xy > vision_max_step_xy_m
                                     ? vision_max_step_xy_m / xy : 1.0f;

                                 hold_target->x += ex * scale;
                                 hold_target->y += ey * scale;
                                 hold_target->z += std::clamp(
                                     ez, -vision_max_step_z_m, vision_max_step_z_m);
                                 vision_active = true;
                             }
                         } else {
                             // 目标已在死区内：守住原 hold_target，同时标记视觉在线
                             vision_active = true;
                         }
                         const bool in_dash_box =
                          (latest_vision->x > 0.05 && latest_vision->x <= dash_trigger_x_m &&
                           std::abs(latest_vision->y) <= dash_trigger_yz_m &&
                           std::abs(latest_vision->z) <= dash_trigger_yz_m);

                      if (in_dash_box) {
                          dash_confirm_ticks++;
                          if (dash_confirm_ticks >= dash_confirm_needed) {
                              dash_ticks = 0;
                              dash_dir_x = std::cos(current.heading);
                              dash_dir_y = std::sin(current.heading);
                              dash_lock_z = hold_target->z;
                              vision_active = false;
                              change_state(MissionState::Dash, "near_aligned");
                          }
                      } else {
                          dash_confirm_ticks = 0;
                      }
                     }
                 }else {
                     dash_confirm_ticks = 0;
                 }
             }
             // 5. 末段前推（Dash）
             if (in_offboard && armed && mission_state == MissionState::Dash &&
                 hold_target.has_value()) {
                 vision_active = false;
                 hold_target->x += dash_dir_x * dash_step_m;
                 hold_target->y += dash_dir_y * dash_step_m;
                 hold_target->z = dash_lock_z;
                 dash_ticks++;

                 if (dash_ticks >= dash_max_ticks) {
                     change_state(MissionState::PostHold, "dash_done");
                 }
             }

             target = *hold_target;
         }
            ////////////////////////////大胆改下//////////////////////////////////////////
         ////////////////////////////大胆改下//////////////////////////////////////////

            px4_msgs::msg::OffboardControlMode heartbeat{};      // 26. 新建心跳消息并值初始化清零（所有控制开关默认全为 false）
            heartbeat.timestamp = node->get_clock()->now().nanoseconds() / 1000;  // 27. 取当前时间，把 ROS 2 纳秒除以 1000 转成 PX4 要求的微秒
            heartbeat.position = true;                           // 28. 只打开“位置控制”开关，其余速度/加速度/姿态开关保持 false

            px4_msgs::msg::TrajectorySetpoint setpoint{};        // 29. 新建目标点消息并值初始化清零
            setpoint.timestamp = heartbeat.timestamp;            // 30. 复用同一微秒时间戳，让目标点和心跳时间完全对齐
         setpoint.position[0] = target.x;
         setpoint.position[1] = target.y;
         setpoint.position[2] = target.z;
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
        [node, position_is_fresh, status_is_fresh, vision_is_fresh,
        &latest_local_position, &latest_status, &hold_target, &reset_count,
        &last_reset, &mission_state, &takeoff_completed, &latest_vision,&vision_active,
        enable_vision_control, standoff_m, unset,state_text]() {
        /*  const LocalPositionSample unavailable{unset, unset, unset, {}};  // 45. 造一个全填 NaN 的“替身空样本”，用于没数据时占位打印 nan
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
*/
        const bool status_fresh = status_is_fresh();
         int nav = -1;
         int arm = -1;
         if (status_fresh) {
             nav = latest_status->nav_state;
             arm = latest_status->arming_state;
         }

         const bool pos_fresh = position_is_fresh();
         const bool locked =
             pos_fresh && status_fresh && hold_target.has_value() &&
             nav == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;

         const LocalPositionSample unavailable{unset, unset, unset, 0, 0, 0, {}, unset, false, 0};
         const auto& current = pos_fresh ? *latest_local_position : unavailable;
         LocalPositionSample target = unavailable;
         if (locked) {
             target = *hold_target;
         } else if (pos_fresh && status_fresh) {
             target = current;
         }

      //  const char* state_name = "ready_wait_arm";
        const char* state_name = state_text(mission_state);
    
    
        /*
      if (mission_state == MissionState::Takeoff) {
          state_name = "takeoff";
      } else if (mission_state == MissionState::Hover) {
          state_name = "hover";
      }
          */


///////////////////////////////////////////////大胆改上/////////////////////////////////////////////////////
            const bool vision_fresh = vision_is_fresh();
            const bool vision_valid =
                vision_fresh && latest_vision.has_value() && latest_vision->valid;
                const bool heading_valid = 
                pos_fresh && 
                std::isfinite(current.heading);


            const double frd_x = latest_vision ? latest_vision->x : unset;
            const double frd_y = latest_vision ? latest_vision->y : unset;
            const double frd_z = latest_vision ? latest_vision->z : unset;

            double d_n = unset;
            double d_e = unset;
            double d_d = unset;
            if (vision_valid && heading_valid) {
                const double dx = frd_x - standoff_m;
                const double dy = frd_y;
                const double dz = frd_z;
                const double c = std::cos(static_cast<double>(current.heading));
                const double s = std::sin(static_cast<double>(current.heading));
                d_n = c * dx - s * dy;
                d_e = s * dx + c * dy;
                d_d = dz;
            }

            double vision_age_s = -1.0;
            if (latest_vision) {
                vision_age_s = std::chrono::duration<double>(
                                std::chrono::steady_clock::now() -
                                latest_vision->received_at)
                                .count();
            }

            RCLCPP_INFO(
                node->get_logger(),
                "nav=%d arm=%d state=%s tk_ok=%s current=(%.3f, %.3f, %.3f) m "
                "locked=%s target=(%.3f, %.3f, %.3f) m resets=%d last_reset=%s",
                nav, arm, state_name, takeoff_completed ? "true" : "false",
                current.x, current.y, current.z, locked ? "true" : "false",
                target.x, target.y, target.z, reset_count, last_reset);

            RCLCPP_INFO(
                node->get_logger(),
                "[vision] valid=%s age=%.3fs hdg=%+.3f hdg_ok=%s hdg_rst=%u "
                "frd=(%+.3f, %+.3f, %+.3f) d_local=(%+.3f, %+.3f, %+.3f) mode=%s vis_active=%s",                vision_valid ? "true" : "false", vision_age_s, current.heading,
                current.heading_good_for_control ? "true" : "false",
                static_cast<unsigned>(current.heading_reset_counter),
                frd_x, frd_y, frd_z, d_n, d_e, d_d,
                enable_vision_control ? "ctrl" : "obs",
                vision_active ? "true" : "false");
});
//////////////////////////////////////////大胆改下/////////////////////////////////////////////////////
        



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
