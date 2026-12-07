// Read-only Gazebo contacts observer. Ground/self contacts are counted separately.
#include <gazebo/gazebo_client.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <mutex>
#include <set>
#include <string>
#include <thread>

std::atomic<bool> running{true};
std::atomic<unsigned long> messages{0}, unwanted{0}, total{0};
std::atomic<unsigned long> forbidden{0};
std::mutex pairs_mutex;
std::set<std::pair<std::string,std::string>> pairs;

bool bad_pair(const std::string &a, const std::string &b) {
  const bool ar=a.find("six_arm::")!=std::string::npos;
  const bool br=b.find("six_arm::")!=std::string::npos;
  return ar!=br && a.find("ground_plane")==std::string::npos
                && b.find("ground_plane")==std::string::npos;
}
bool forbidden_pair(const std::string &a,const std::string &b) {
  if(!bad_pair(a,b))return false;
  const auto &robot=a.find("six_arm::")!=std::string::npos?a:b;
  const auto &other=a.find("six_arm::")!=std::string::npos?b:a;
  bool cargo=other.find("red_cube_")!=std::string::npos || other.find("blue_cube_")!=std::string::npos;
  bool tool=robot.find("gripper")!=std::string::npos || robot.find("::link6::")!=std::string::npos;
  return !(cargo && tool);
}
void contacts(ConstContactsPtr &msg) {
  ++messages;
  for(int i=0;i<msg->contact_size();++i) {
    ++total;
    const auto &c=msg->contact(i);
    if(bad_pair(c.collision1(),c.collision2())) {
      ++unwanted;
      if(forbidden_pair(c.collision1(),c.collision2()))++forbidden;
      std::lock_guard<std::mutex> guard(pairs_mutex);
      pairs.insert({c.collision1(),c.collision2()});
    }
  }
}
void stop(int) { running=false; }
int main(int argc,char **argv) {
  if(argc>1 && std::string(argv[1])=="--self-test") {
    if(!bad_pair("six_arm::base::collision","officeroom::wall::collision") ||
        bad_pair("six_arm::wheel::collision","ground_plane::link::collision") ||
        bad_pair("six_arm::a::collision","six_arm::b::collision") ||
        forbidden_pair("six_arm::gripper_finger_link1::collision","red_cube_1::link::collision") ||
        !forbidden_pair("six_arm::base_footprint::collision","red_cube_1::link::collision")) return 1;
    std::cout<<"contact pair tests PASS\n";return 0;
  }
  std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
  gazebo::client::setup(argc,argv);
  gazebo::transport::NodePtr node(new gazebo::transport::Node());node->Init("my_world");
  auto sub=node->Subscribe("~/physics/contacts",contacts);
  while(running) {
    std::cout<<"{\"messages\":"<<messages<<",\"all_contacts\":"<<total
             <<",\"robot_non_ground_contacts\":"<<unwanted
             <<",\"forbidden_robot_contacts\":"<<forbidden<<"}"<<std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }
  {std::lock_guard<std::mutex> guard(pairs_mutex);
   for(const auto &p:pairs)std::cout<<"CONTACT_PAIR "<<p.first<<" | "<<p.second<<std::endl;}
  gazebo::client::shutdown();return 0;
}
