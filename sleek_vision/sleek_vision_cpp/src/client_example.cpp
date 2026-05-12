#include <cstdio>
#include <iostream>

#include <sleek_vision_cpp/client_node.h>

int main(void)
{
  printf("hello world sleek_vision_cpp package\n");

  client::node my_client = client::node();
  my_client.placeholder();
  
  return 0;
}
