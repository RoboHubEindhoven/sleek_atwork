#include "sleek_vision_cpp/client_node.h"

#include <iostream>

namespace client
{
    node::node() {}

    std::vector<Object> get_detected_objects(void)
    {
        std::vector<Object> objects;

        // TODO
        std::cout << "get_detected_objects called!" << std::endl;

        return objects;
    }

    bool set_detected_objects(const std::vector<Object> &objects)
    {
        // TODO
        std::cout << "set_detected_objects called!" << std::endl;

        (void) objects;

        return false;
    }

    void node::placeholder(void)
    {
        std::cout << "I'm a placeholder!" << std::endl;
    }
} // namespace client
