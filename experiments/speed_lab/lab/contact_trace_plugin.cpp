// Diagnostics only: keep contact details and count them inside the world update.
// No geometry, mass, friction, force, collision response, or pose is changed.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/common/Events.hh>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <set>
#include <unistd.h>

namespace gazebo {
class SpeedContactTrace : public SystemPlugin {
  event::ConnectionPtr connection;
  physics::WorldPtr world;
  std::string path;
  unsigned long ticks=0,total=0,external=0,forbidden=0;
  std::set<std::string> reported_pairs;
  std::chrono::steady_clock::time_point last;
public:
  void Load(int,char**) override {
    const char *p=std::getenv("AIC_CONTACT_STATE");
    if(!p || !*p)throw std::runtime_error("AIC_CONTACT_STATE must name an approved diagnostic file");
    path=p;last=std::chrono::steady_clock::now();
    connection=event::Events::ConnectWorldUpdateEnd(std::bind(&SpeedContactTrace::Update,this));
  }
  void Update() {
    if(!world)world=physics::get_world("my_world");
    if(!world)return;
    auto manager=world->Physics()->GetContactManager();
    manager->SetNeverDropContacts(true);
    ++ticks;
    for(unsigned i=0;i<manager->GetContactCount();++i) {
      auto c=manager->GetContact(i);
      if(!c || !c->collision1 || !c->collision2)continue;
      ++total;
      std::string a=c->collision1->GetScopedName(),b=c->collision2->GetScopedName();
      bool ar=a.find("six_arm::")!=std::string::npos,br=b.find("six_arm::")!=std::string::npos;
      if(ar==br || a.find("ground_plane")!=std::string::npos || b.find("ground_plane")!=std::string::npos)continue;
      ++external;
      const std::string &robot=ar?a:b,&other=ar?b:a;
      bool resource=other.find("red_cube_")!=std::string::npos || other.find("blue_cube_")!=std::string::npos;
      bool tool=robot.find("gripper")!=std::string::npos || robot.find("::link6::")!=std::string::npos;
      if(!(resource && tool)) {
        ++forbidden;
        std::string pair=robot+" | "+other;
        if(reported_pairs.size()<64 && reported_pairs.insert(pair).second) {
          std::ofstream evidence(path+".pairs.log",std::ios::app);
          evidence<<getpid()<<" "<<world->SimTime().Double()<<" "<<pair<<"\n";
        }
      }
    }
    auto now=std::chrono::steady_clock::now();
    if(std::chrono::duration<double>(now-last).count()<.1)return;
    last=now;
    double wall=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    std::ofstream f(path+".tmp");
    f<<"{\"pid\":"<<getpid()<<",\"ticks\":"<<ticks<<",\"all_contacts\":"<<total
     <<",\"robot_non_ground_contacts\":"<<external<<",\"forbidden_robot_contacts\":"<<forbidden
     <<",\"sim_time\":"<<world->SimTime().Double()<<",\"wall_time\":"<<std::fixed<<wall
     <<",\"never_drop_contact_details\":true}";
    f.close();std::rename((path+".tmp").c_str(),path.c_str());
  }
};
GZ_REGISTER_SYSTEM_PLUGIN(SpeedContactTrace)
}
