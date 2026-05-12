#pragma once

#include <sleek_vision_interfaces/srv/get_detected_objects.hpp>
#include <sleek_vision_interfaces/srv/set_detected_objects.hpp>
#include <sleek_vision_interfaces/msg/object.hpp>

#include <vector>

using sleek_vision_interfaces::srv::GetDetectedObjects;
using sleek_vision_interfaces::srv::SetDetectedObjects;
using sleek_vision_interfaces::msg::Object;


namespace client
{
    class node
    {
        public:
            node();

            std::vector<Object> get_detected_objects(void);
            bool set_detected_objects(const std::vector<Object> &objects);

            void placeholder(void);
    };
} // namespace client
