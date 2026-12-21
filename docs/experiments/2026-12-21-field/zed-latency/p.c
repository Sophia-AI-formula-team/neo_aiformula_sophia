#include <rcl/rcl.h>
#include <sensor_msgs/msg/image.h>
#include <sensor_msgs/msg/camera_info.h>
#include <stdio.h>
#include <time.h>
#include <stdlib.h>
#include <unistd.h>
#define OK(x) if((x)!=RCL_RET_OK){fprintf(stderr,"failure %s\n",#x);return 1;}
long long now(){struct timespec t;clock_gettime(CLOCK_REALTIME,&t);return t.tv_sec*1000000000LL+t.tv_nsec;}
int main(int argc,char** argv){
rcl_allocator_t a=rcl_get_default_allocator();
rcl_init_options_t o=rcl_get_zero_initialized_init_options();
rcl_context_t c=rcl_get_zero_initialized_context();
OK(rcl_init_options_init(&o,a));OK(rcl_init(0,NULL,&o,&c));
rcl_node_t n=rcl_get_zero_initialized_node();
rcl_node_options_t no=rcl_node_get_default_options();
OK(rcl_node_init(&n,"zed_timestamp_probe","/",&c,&no));
rcl_subscription_options_t so=rcl_subscription_get_default_options();
so.qos=rmw_qos_profile_sensor_data;so.qos.depth=1;
rcl_subscription_t sub[2]={rcl_get_zero_initialized_subscription(),rcl_get_zero_initialized_subscription()};
OK(rcl_subscription_init(&sub[0],&n,ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,Image),argv[1],&so));
OK(rcl_subscription_init(&sub[1],&n,ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,CameraInfo),argv[2],&so));
void *msgs[]={sensor_msgs__msg__Image__create(),sensor_msgs__msg__CameraInfo__create()};
long long end=now()+atoll(argv[3])*1000000000LL;
while(now()<end){
 for(int i=0;i<2;i++){
 rmw_message_info_t m={0};long long before=now();
 if(rcl_take(&sub[i],msgs[i],&m,NULL)==RCL_RET_OK){
 long long t=now();builtin_interfaces__msg__Time* stamp=(builtin_interfaces__msg__Time*)msgs[i];
 printf("%d,%lld,%lld,%lld,%lld,%lld\n",i,stamp->sec*1000000000LL+stamp->nanosec,(long long)m.source_timestamp,(long long)m.received_timestamp,before,t);
 }}
 usleep(500);
}
for(int i=0;i<2;i++){OK(rcl_subscription_fini(&sub[i],&n));}
OK(rcl_node_fini(&n));OK(rcl_shutdown(&c));return 0;
}
