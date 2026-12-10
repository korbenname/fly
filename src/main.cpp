#include <rclcpp/rclcpp.hpp>
#include <memory>
#include "fc01_reader.hpp"

int main(int argc,char *argv[]){

    rclcpp::init(argc,argv);

    auto node = std::make_shared<FC01Reader>();

    rclcpp::spin(node);








    rclcpp::shutdown(); 



    return 0;



}
















