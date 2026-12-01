#pragma once
#include <cmath>
#include <cstdint>
#include <string>

namespace d1manual {
// Vendor enums: mode 1/2/3; motion 1 is a transition, 5/6/7 are stable.
struct State {
  bool present=false, connected=false, owned=false, fatal=false;
  int mode=0, motion=0, source=0, speed=0, soft=0, hardware=0;
  int head_direction=0, robot_mode=0;
  // Copied from RobotState, never synthesized from a command or its write ACK.
  bool actual_speed_present=false;
  double actual_forward=0., actual_lateral=0., actual_yaw=0.;
  std::uint64_t sequence=0, loss_sequence=0;
  double received=0.;
};
enum class Action { Take, Release, Mode, Stand, Lie, Crawl, Lock, Speed, Estop, Recover, Count };
struct Request { Action action; int value=0; };
struct Velocity {
  float lateral=0, forward=0, yaw=0;
  bool nonzero()const{return lateral!=0||forward!=0||yaw!=0;}
};
inline int standingStatus(int mode){return mode==1?5:mode==2?6:mode==3?7:0;}
inline bool fresh(const State&s,double now){return s.present&&now>=s.received&&now-s.received<=3.;}
inline void applyControlSource(State&s,int source){
  if(source!=2&&s.owned){s.owned=false;++s.loss_sequence;}
  s.source=source;
}
inline void applyControlLost(State&s){s.owned=false;++s.loss_sequence;}
inline bool matches(const Request&r,const State&s){
  switch(r.action) {
    case Action::Take:return s.source==2;
    case Action::Release:return !s.owned;
    case Action::Mode:return standingStatus(r.value)!=0&&s.mode==r.value&&s.motion==standingStatus(r.value);
    case Action::Stand:return standingStatus(s.mode)!=0&&s.motion==standingStatus(s.mode);
    case Action::Lie:return s.motion==2;
    case Action::Crawl:return s.motion==3;
    case Action::Lock:return s.motion==4;
    case Action::Speed:return s.speed==r.value;
    case Action::Estop:return s.soft==2;
    case Action::Recover:return s.soft==1;
    default:return false;
  }
}
inline bool transitionConfirmed(const Request&r,const State&before,const State&current,
                                double now,bool ack_received,double sent_at=0.){
  if(!ack_received||!current.connected)return false;
  // Successful ownership ACKs are explicit server results. Release does not
  // depend on when the separate 1 Hz source/posture report changes.
  if(r.action==Action::Release)return true;
  if(r.action==Action::Take)
    return fresh(current,now)&&current.source==2&&current.loss_sequence==before.loss_sequence;
  if(!fresh(current,now)||current.sequence<=before.sequence||
     current.received<sent_at||!matches(r,current))return false;
  if(r.action==Action::Estop)return true;
  return current.owned&&current.source==2&&current.loss_sequence==before.loss_sequence;
}
// SetMode automatically stands the robot. A mode choice remains local until
// the user actually selects Stand; Lie/Crawl must not first raise the robot.
inline Request postureRequest(int selected_mode,const State&current,Action posture){
  if(posture==Action::Stand&&selected_mode!=current.mode)return {Action::Mode,selected_mode};
  return {posture};
}
inline std::string deny(const Request&r,const State&s,double now){
  if(!s.connected)return "SDK 未连接";
  // A stop request never waits for posture telemetry.
  if(r.action==Action::Estop)return {};
  if(r.action==Action::Release)
    return s.owned?std::string{}:"本脚本未持有控制权";
  if(!fresh(s,now))return "等待机器人状态（SDK 状态约 1 Hz）";
  if(r.action==Action::Take)return s.source==1?"APP 正在控制，请退出 APP 后按 T 重试":std::string{};
  if(!s.owned||s.source!=2)return "当前未持有控制权，按 T 申请";
  if(r.action==Action::Recover)return s.hardware==2?"硬件急停仍触发，请先在实机解除":std::string{};
  if(s.soft==2||s.hardware==2)return "急停已触发；软件急停可按 R 单独解除";
  if(s.fatal)return "机器人上报故障，请先检查实机";
  if(s.motion==1)return "机器人正在起身，请等待状态转换完成";
  if(r.action==Action::Mode&&(r.value<1||r.value>3))return "模式必须为 1、2 或 3";
  if(r.action==Action::Speed&&(r.value<1||r.value>3))return "速度档必须为 1、2 或 3";
  return {};
}
inline std::string movementDeny(const State&s,double now){
  const auto base=deny({Action::Stand},s,now);if(!base.empty())return base;
  if(s.mode==2)return "原地模式不支持 Move；按 M 切换通用模式";
  if(!((s.mode==1&&s.motion==5)||(s.mode==3&&s.motion==7)))
    return "当前不是可移动姿态；按 P 选择站立";
  return {};
}
inline Velocity keyVelocity(char key,float fraction){
  if(!std::isfinite(fraction)||fraction<=0||fraction>1)return {};
  if(key>='A'&&key<='Z')key=static_cast<char>(key-'A'+'a');
  switch(key) {
    case 'w':return {0,fraction,0};
    case 's':return {0,-fraction,0};
    case 'a':return {fraction,0,0};
    case 'd':return {-fraction,0,0};
    case 'j':return {0,0,fraction};
    case 'l':return {0,0,-fraction};
    default:return {};
  }
}
// A terminal does not provide key-up events. Only fresh keyboard repeats
// renew motion intent; state refreshes never renew it.
class KeyboardIntent {
public:
  void key(char c,float fraction,double now){value_=keyVelocity(c,fraction);until_=now+.30;}
  void stop(){value_={};until_=0.;}
  Velocity sample(double now)const{return now<until_?value_:Velocity{};}
private: Velocity value_;double until_=0.;
};
// Terminal escape/paste bytes are not manual control commands. Keep the
// decoder independent of the terminal/SDK so malformed input is testable.
class TerminalKeyDecoder {
public:
  int feed(char c,double now){
    constexpr const char*end="\033[201~";
    if(paste_){
      if(c=='\033')paste_end_="\033";
      else if(!paste_end_.empty()){
        paste_end_+=c;
        if(paste_end_==end){paste_=false;paste_end_.clear();}
        else if(std::string(end).compare(0,paste_end_.size(),paste_end_)!=0)paste_end_.clear();
      }
      return -1;
    }
    if(escape_.size()==1&&now-escape_started_>.05)escape_.clear();
    if(c=='\033'){escape_="\033";escape_started_=now;return -1;}
    if(!escape_.empty()){
      escape_+=c;
      if(escape_.size()==2&&c!='['&&c!='O')escape_.clear();
      else if(escape_.size()>=3&&static_cast<unsigned char>(c)>=0x40&&static_cast<unsigned char>(c)<=0x7e){
        if(escape_=="\033[200~")paste_=true;
        escape_.clear();
      }else if(escape_.size()>32)escape_.clear();
      return -1;
    }
    return static_cast<unsigned char>(c);
  }
private:
  std::string escape_,paste_end_;
  double escape_started_=0.;
  bool paste_=false;
};
inline std::string modeName(int mode){return mode==1?"通用":mode==2?"原地":mode==3?"登阶":"未知";}
inline std::string headDirectionName(int direction){return direction==1?"头为前":direction==2?"尾为前":"未知";}
inline std::string robotModeName(int mode){return mode==1?"NAV":mode==2?"SPORT":"未知";}
inline std::string motionName(int s){
  switch(s){case 1:return "起身中";case 2:return "卧倒";case 3:return "匍匐";case 4:return "锁定";
    case 5:return "通用站立";case 6:return "原地站立";case 7:return "登阶站立";
    case 8:return "高台";case 9:return "瘦身";case 10:return "步态";default:return "未知";}
}
} // namespace d1manual
