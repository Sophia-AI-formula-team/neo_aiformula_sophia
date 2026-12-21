#include <sl/Camera.hpp>
#include <chrono>
#include <thread>
#include <cstdio>
using namespace std::chrono;
long long ns(){return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();}
int main(int argc,char**argv){
 sl::Camera cam;sl::InitParameters p;
 p.camera_resolution=sl::RESOLUTION::HD1080;
 p.camera_fps=60;p.depth_mode=sl::DEPTH_MODE::NONE;p.enable_image_enhancement=true;
 p.grab_compute_capping_fps=atoi(argv[1]);
 auto e=cam.open(p);
 if(e!=sl::ERROR_CODE::SUCCESS){fprintf(stderr,"open failure %d\n",int(e));return 1;}
 sl::Mat left; auto t0=ns(); long long tick=t0;
 int total=atoi(argv[2]);
 for(int i=0;i<total && ns()-t0<15000000000LL;++i){
 auto b=ns();if(cam.grab()!=sl::ERROR_CODE::SUCCESS)continue;
 auto g=ns();auto stamp=cam.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds();
 auto sdk=cam.getTimestamp(sl::TIME_REFERENCE::CURRENT).getNanoseconds();
 auto r=cam.retrieveImage(left,sl::VIEW::LEFT,sl::MEM::CPU,sl::Resolution(640,360));
 auto end=ns();if(r!=sl::ERROR_CODE::SUCCESS)continue;
 printf("%d,%lld,%lld,%lld,%lld,%lld,%lld\n",i,b,g,(long long)stamp,(long long)sdk,end,(long long)left.timestamp.getNanoseconds());
 if(atoi(argv[3]) && i<total/2){
 auto wait=33333333-(ns()-tick);if(wait>0)std::this_thread::sleep_for(nanoseconds(wait));tick=ns();}
 }
 cam.close();
}
