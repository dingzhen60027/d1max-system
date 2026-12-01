#pragma once
// Standalone SDK remote control. No ROS or navigation dependencies.
#include "manual_control_core.hpp"
#include <robot_sdk/sdk_client.hpp>
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

using namespace d1manual;
using Clock=std::chrono::steady_clock;
inline volatile std::sig_atomic_t quitting=0;
inline double monotonic(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
struct Ack {std::uint64_t sequence=0;int value=0;std::uint32_t error=0;std::string reason;};
struct PendingAck {bool outstanding=false;int value=0;std::uint64_t loss_sequence=0;};
struct WriteResult {
  std::mutex mutex;
  bool complete=false;
  std::error_code error;
  void finish(const std::error_code&e){
    std::lock_guard<std::mutex>lock(mutex);
    if(!complete){complete=true;error=e;}
  }
  std::pair<bool,std::error_code> read(){std::lock_guard<std::mutex>lock(mutex);return {complete,error};}
};
struct Cache {
  std::mutex mutex;
  State state;
  std::array<Ack,static_cast<unsigned>(Action::Count)> acks{};
  std::array<PendingAck,static_cast<unsigned>(Action::Count)> pending{};
  std::uint64_t ack_sequence=0, error_sequence=0;
  std::string last_error;
  bool cleanup_control_owed=false;
  void ack(Action a,int value=0,std::uint32_t error=0,const std::string&reason={}){
    std::lock_guard<std::mutex> lock(mutex);
    const auto index=static_cast<unsigned>(a);
    acks[index]={++ack_sequence,value,error,reason.substr(0,160)};
    auto&flight=pending[index];
    const bool completes=flight.outstanding&&
      ((a!=Action::Mode&&a!=Action::Speed)||value==flight.value);
    if(completes){
      if(a==Action::Take&&!error&&state.source!=1&&flight.loss_sequence==state.loss_sequence)
        cleanup_control_owed=true;
      if(a==Action::Release&&!error){cleanup_control_owed=false;state.owned=false;}
      flight.outstanding=false;
    }
  }
  void error(const std::error_code&e){
    if(!e)return;
    std::lock_guard<std::mutex> lock(mutex);
    ++error_sequence;last_error=e.message().substr(0,160);
  }
};
class Data final:public robot_sdk::IDataCallback {
public:
  explicit Data(std::shared_ptr<Cache> c):c_(std::move(c)){}
  void OnRobotStateData(const robot_sdk::RobotState&s)override{
    std::lock_guard<std::mutex> lock(c_->mutex);auto&v=c_->state;
    v.present=true;v.received=monotonic();++v.sequence;
    const bool owned_before=v.owned;
    v.mode=int(s.sport_mode);v.motion=int(s.motion_status);applyControlSource(v,int(s.control_source));
    if(v.source==1&&c_->cleanup_control_owed&&!owned_before)applyControlLost(v);
    if((owned_before&&!v.owned)||v.source==1)c_->cleanup_control_owed=false;
    v.speed=int(s.speed_level);v.soft=int(s.software_emergency_status);v.hardware=int(s.hardware_emergency_status);
    v.head_direction=int(s.head_direction);v.robot_mode=int(s.robot_mode);
    v.actual_forward=s.speed.line;v.actual_lateral=s.speed.translation;v.actual_yaw=s.speed.angle;
    v.actual_speed_present=std::isfinite(v.actual_forward)&&std::isfinite(v.actual_lateral)&&std::isfinite(v.actual_yaw);
  }
  void OnControlLost(const robot_sdk::ControlLostInfo&)override{
    std::lock_guard<std::mutex> lock(c_->mutex);applyControlLost(c_->state);c_->cleanup_control_owed=false;
  }
  void OnFaultData(const robot_sdk::FaultDatas&f)override{
    std::lock_guard<std::mutex> lock(c_->mutex);
    for(const auto&v:f)if(v.level==robot_sdk::FaultLevel::FatalError||v.level==robot_sdk::FaultLevel::Error){
      c_->state.fatal=true;c_->last_error=v.message.substr(0,160);
    }
  }
private:std::shared_ptr<Cache>c_;
};
class Controls final:public robot_sdk::IControlCallback {
public:
  explicit Controls(std::shared_ptr<Cache>c):c_(std::move(c)){}
  void OnMode(int v)override{c_->ack(Action::Mode,v);}
  void OnStandUp()override{c_->ack(Action::Stand);}
  void OnLieDown()override{c_->ack(Action::Lie);}
  void OnCrawl()override{c_->ack(Action::Crawl);}
  void OnLocked()override{c_->ack(Action::Lock);}
  void OnSpeed(int v)override{c_->ack(Action::Speed,v);}
  void OnSoftEmergencyStop(bool v)override{c_->ack(v?Action::Estop:Action::Recover);}
  void OnTakeControlAck(const robot_sdk::TakeControlAck&a)override{c_->ack(Action::Take,0,a.error_code,a.reason);}
  void OnReleaseControlAck(const robot_sdk::ReleaseControlAck&a)override{c_->ack(Action::Release,0,a.error_code,a.reason);}
private:std::shared_ptr<Cache>c_;
};
class ControlInput {
public:
  virtual ~ControlInput()=default;
  virtual int key(int timeout=50)=0;
  virtual bool cancelOperation()const{return false;}
};
class SessionLock {
public:
  SessionLock(){
    // Shared OS-level SDK session lock, not an import or a navigation service.
    const auto path="/run/user/"+std::to_string(getuid())+"/d1max-sdk-monitor.lock";
    fd_=open(path.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
    if(fd_<0)throw std::runtime_error("无法打开 SDK 会话锁："+path);
    if(flock(fd_,LOCK_EX|LOCK_NB)!=0){close(fd_);fd_=-1;
      throw std::runtime_error("另一个 SDK 客户端正在使用会话。请先正常关闭它，再运行遥控脚本。");}
  }
  ~SessionLock(){if(fd_>=0)close(fd_);}
private:int fd_=-1;
};
struct Options {std::string ip="192.168.168.168",port="8081";float fraction=.10f;double transition_timeout=20.;};
class Console {
public:
  Console(Options o,ControlInput&t,std::ostream&out=std::cout,std::ostream&err=std::cerr,
          std::function<void(State)>observer={}):options_(std::move(o)),terminal_(t),
          cache_(std::make_shared<Cache>()),out_(out),err_(err),observer_(std::move(observer)){
    robot_sdk::ConnectionConfig config;config.auto_reconnect=false;config.connect_timeout_ms=5000;
    auto cache=cache_;sdk_=std::make_unique<robot_sdk::SDKClient>([cache](const auto&e){cache->error(e);},config);
    sdk_->SetDataCallback(std::make_shared<Data>(cache_));
    sdk_->SetControlCallback(std::make_shared<Controls>(cache_));
  }
  ~Console(){shutdown();}
  // Both frontends use the same SDK transaction, ownership and stop handling.
  State snapshot(){return state();}
  bool request(Request r){return perform(r);}
  bool requestPosture(int mode,Action action){
    selected_mode_=mode;return perform(postureRequest(mode,state(),action));
  }
  void setPower(float value){options_.fraction=value;}
  void jog(){move();}
  bool requestStop(){return stop(true);}
  bool connect(){
    if(quitting)return false;
    out_<<"连接 "<<options_.ip<<":"<<options_.port<<" …"<<std::flush;
    auto result=std::make_shared<WriteResult>();
    const auto e=sdk_->Connect(options_.ip,options_.port,false,[result](const auto&e){result->finish(e);});
    if(e){out_<<"\n连接失败：" <<e.message()<<'\n';return false;}
    const double until=monotonic()+8.;
    while(!quitting&&monotonic()<until){
      const auto connection=result->read();
      if(connection.second){out_<<"\n连接失败："<<connection.second.message()<<'\n';return false;}
      auto s=state();if(s.connected&&fresh(s,monotonic())){
        selected_mode_=standingStatus(s.mode)?s.mode:1;
        out_<<" 已连接\n";show();return true;
      }
      const int k=terminal_.key();if(k=='x'||k=='X')quitting=1;
      if((k=='e'||k=='E')&&sdk_->IsConnected())perform({Action::Estop});
    }
    out_<<"\n未收到连接或机器人状态。检查 IP、网络及 APP 主会话。\n";return false;
  }
  void run(){
    if(perform({Action::Take}))perform({Action::Speed,1});
    selectMode();selectPosture();menu();
    while(!quitting){
      const int k=terminal_.key();
      switch(k){
        case 'm':case 'M':selectMode();selectPosture();menu();break;
        case 'p':case 'P':selectPosture();menu();break;
        case 'v':case 'V':move();menu();break;
        case 't':case 'T':if(perform({Action::Take}))perform({Action::Speed,1});menu();break;
        case 'o':case 'O':perform({Action::Release});menu();break;
        case 'e':case 'E':perform({Action::Estop});menu();break;
        case 'r':case 'R':perform({Action::Recover});menu();break;
        case ' ':stop(true);break;
        case 'i':case 'I':show();break;
        case 'x':case 'X':quitting=1;break;
        default:break;
      }
    }
  }
private:
  State state(){
    const bool connected=sdk_->IsConnected();
    State copy;
    {std::lock_guard<std::mutex> lock(cache_->mutex);cache_->state.connected=connected;
      if(!connected)cache_->state.owned=false;
      copy=cache_->state;}
    if(observer_)observer_(copy);
    return copy;
  }
  std::error_code dispatch(Request r,const std::shared_ptr<WriteResult>&result){
    auto cb=[result](const auto&e,std::size_t){result->finish(e);};
    switch(r.action){
      case Action::Take:return sdk_->TakeControl(0,cb);
      case Action::Release:return sdk_->ReleaseControl(0,cb);
      case Action::Mode:return sdk_->SetMode(r.value,0,cb);
      case Action::Stand:return sdk_->StandUp(0,cb);
      case Action::Lie:return sdk_->LieDown(0,cb);
      case Action::Crawl:return sdk_->Crawl(0,cb);
      case Action::Lock:return sdk_->Locked(0,cb);
      case Action::Speed:return sdk_->SetSpeed(r.value,0,cb);
      case Action::Estop:return sdk_->SoftEmergencyStop(true,0,cb);
      case Action::Recover:return sdk_->SoftEmergencyStop(false,0,cb);
      default:return std::make_error_code(std::errc::invalid_argument);
    }
  }
  bool perform(Request r){
    if(quitting)return false;
    // Emergency stop is independent of an ordinary zero-write/ACK stall.
    if(r.action==Action::Recover){if(!stop(true))return false;}
    else if(r.action!=Action::Take&&r.action!=Action::Release&&r.action!=Action::Estop&&!stop())return false;
    else if(r.action==Action::Release)stop();
    auto s=state();const auto why=deny(r,s,monotonic());
    if(!why.empty()){out_<<"\n"<<why<<'\n';return false;}
    if(r.action==Action::Take&&!s.owned&&pending_move_&&!pending_move_->read().first){
      out_<<"旧移动发送仍未结束；暂不接管，避免旧指令恢复。可 X 退出重连。\n";return false;
    }
    if(r.action==Action::Take&&s.owned){
      if(!stop(true))return false;
      s=state();
      if(s.owned&&s.source==2){out_<<"当前已持有控制权\n";return true;}
    }
    if(r.action!=Action::Take&&r.action!=Action::Release&&r.action!=Action::Estop&&
       matches(r,s)){out_<<"当前已是所选状态\n";return true;}
    std::uint64_t ack_before;bool outstanding=false;std::string updated_why;
    {std::lock_guard<std::mutex> lock(cache_->mutex);
      const auto index=static_cast<unsigned>(r.action);
      auto&flight=cache_->pending[index];
      outstanding=flight.outstanding;
      if(r.action==Action::Take&&cache_->pending[static_cast<unsigned>(Action::Release)].outstanding)
        outstanding=true;
      updated_why=deny(r,cache_->state,monotonic());
      if(!outstanding&&updated_why.empty()){
        // Releasing revokes local sending immediately, not at the next 1 Hz report.
        if(r.action==Action::Release)applyControlLost(cache_->state);
        s=cache_->state;
        flight={true,r.value,s.loss_sequence};
      }
      ack_before=cache_->ack_sequence;
    }
    if(!updated_why.empty()){out_<<updated_why<<'\n';return false;}
    if(outstanding){
      out_<<"上一条同类命令回执未到，未重复发送。可按 E 急停或 X 退出。\n";return false;
    }
    auto written=std::make_shared<WriteResult>();
    const double sent_at=monotonic();const auto e=dispatch(r,written);
    if(e){
      {std::lock_guard<std::mutex>lock(cache_->mutex);cache_->pending[static_cast<unsigned>(r.action)].outstanding=false;}
      out_<<"发送失败："<<e.message()<<'\n';return false;
    }
    out_<<"等待机器人确认状态…（E 急停 / X 退出）"<<std::flush;
    const double until=monotonic()+options_.transition_timeout;
    bool ack_received=false;
    while(!quitting&&monotonic()<until){
      if(terminal_.cancelOperation()&&r.action!=Action::Estop){
        out_<<"\n已中断等待；已发送的姿态命令以机器人实际状态为准\n";return false;
      }
      auto current=state();Ack ack;
      {std::lock_guard<std::mutex> lock(cache_->mutex);
        ack=cache_->acks[static_cast<unsigned>(r.action)];}
      const auto write=written->read();
      if(write.second){out_<<"\nSDK 写入失败：" <<write.second.message()<<'\n';return false;}
      if(!current.connected){out_<<"\n连接已断开，不自动重连或继续旧命令\n";return false;}
      if(r.action==Action::Take&&(current.loss_sequence!=s.loss_sequence||current.source==1)){
        out_<<"\n申请期间控制权已丢失，请按 T 重新申请\n";return false;
      }
      if(ack.sequence>ack_before){
        if(ack.error){
          out_<<"\n控制权请求被拒绝，错误码 "<<ack.error;
          if(!ack.reason.empty())out_<<"："<<ack.reason;
          out_<<'\n';return false;
        }
        ack_received=(r.action!=Action::Mode&&r.action!=Action::Speed)||ack.value==r.value;
      }
      if(transitionConfirmed(r,s,current,monotonic(),ack_received,sent_at)){
        if(r.action==Action::Take){
          // A late loss event cannot be undone by a delayed TakeControl ACK.
          bool granted=false;
          {std::lock_guard<std::mutex> lock(cache_->mutex);
            granted=cache_->state.loss_sequence==s.loss_sequence&&cache_->state.source==2&&
                    cache_->state.connected&&cache_->state.sequence>=current.sequence;
            if(granted)cache_->state.owned=true;}
          if(!granted){out_<<"\n申请期间控制权已丢失\n";return false;}
        }
        if(r.action==Action::Release){std::lock_guard<std::mutex> lock(cache_->mutex);cache_->state.owned=false;}
        if(r.action==Action::Take&&!stop(true))return false;
        out_<<(r.action==Action::Release?" 控制权释放回执已确认\n":" 已上报目标状态\n");show();return true;
      }
      if(r.action!=Action::Take&&r.action!=Action::Estop&&r.action!=Action::Release&&
         (current.loss_sequence!=s.loss_sequence||!current.owned||current.source!=2)){
        out_<<"\n控制权已丢失，请按 T 重新申请\n";return false;
      }
      const int k=terminal_.key();
      if(k=='x'||k=='X')quitting=1;
      if(k=='e'||k=='E'){
        if(r.action!=Action::Estop){out_<<"\n";perform({Action::Estop});return false;}
      }
    }
    out_<<"\n状态转换未确认，不自动重发。";show();return false;
  }
  void show(){
    const auto s=state();
    const bool current=s.connected&&fresh(s,monotonic());
    out_<<(current?"当前状态":!s.present?"等待状态":s.connected?"最近状态（已过期）":"最近状态（连接已断开）")
      <<" | 模式 "<<modeName(s.mode)<<" | 姿态 "<<motionName(s.motion)
      <<" | 控制权 "<<(s.owned&&s.source==2?"本脚本":"未持有")
      <<" | 软件急停 "<<(s.soft==2?"触发":s.soft==1?"未触发":"未知")
      <<" | 头尾 "<<headDirectionName(s.head_direction)<<" | 高级模式 "<<robotModeName(s.robot_mode)<<'\n';
    if(s.actual_speed_present){
      const auto flags=out_.flags();const auto precision=out_.precision();
      out_<<(current?"实际速度上报":"最近速度上报（非当前状态）")<<std::fixed<<std::setprecision(3)
        <<"：前后="<<s.actual_forward<<" m/s，横移="<<s.actual_lateral
        <<" m/s，转向="<<s.actual_yaw<<" rad/s\n";
      out_.flags(flags);out_.precision(precision);
    }else out_<<"实际速度上报：未收到有效数据\n";
    if(selected_mode_!=s.mode)out_<<"待用模式 "<<modeName(selected_mode_)<<"（选择站立时应用）\n";
  }
  void menu(){
    out_<<"\nM 模式  P 姿态  V 移动  T 申请控制  O 释放控制\n"
      <<"I 状态  空格停止  E 急停  R 解除软件急停  X 退出\n> "<<std::flush;
  }
  int choose(const char*text,int largest){
    out_<<'\n'<<text<<'\n'<<std::flush;
    while(!quitting){
      const int k=terminal_.key();if(k>=0){
        if(k=='\n'||k=='\r')continue;
        if(k=='e'||k=='E'){perform({Action::Estop});return '0';}
        if(k=='x'||k=='X'){quitting=1;return '0';}
        if(k==' '){stop(true);continue;}
        if(k>='0'&&k<='0'+largest)return k;
        out_<<"请选择 0～"<<largest<<"，或 X 退出\n";
      }
    }return '0';
  }
  void selectMode(){
    const int k=choose("待用模式：1 通用  2 原地  3 登阶  0 保持\n这里只选模式；选择站立后才应用，切换模式会自动起身。",3);
    if(k>='1'&&k<='3'){
      selected_mode_=k-'0';out_<<"已选 "<<modeName(selected_mode_)<<'\n';
    }
  }
  void selectPosture(){
    if(quitting)return;
    const int k=choose("姿态：1 站立  2 卧倒  3 匍匐  4 锁定  0 返回",4);
    if(k>='1'&&k<='4'){
      const Action actions[]={Action::Stand,Action::Lie,Action::Crawl,Action::Lock};
      perform(postureRequest(selected_mode_,state(),actions[k-'1']));
    }
  }
  bool waitMotionWrite(const std::shared_ptr<WriteResult>&result,bool require_success){
    if(!result)return true;
    const double until=monotonic()+.5;
    while(monotonic()<until){
      const auto written=result->read();
      if(written.first){
        if(require_success&&written.second){write_error_=written.second.message();return false;}
        if(!require_success&&written.second)out_<<"Move 发送失败："<<written.second.message()<<'\n';
        return true;
      }
      const auto s=state();
      if(!s.connected||!s.owned||s.source!=2){write_error_="SDK 连接或控制权已失去";return false;}
      // Keep terminal emergency/exit responsive while writes are pending.
      const int k=terminal_.key(10);
      if(k=='x'||k=='X')quitting=1;
      if((k=='e'||k=='E')&&!quitting){
        perform({Action::Estop});write_error_="已请求软件急停";return false;
      }
    }
    write_error_="发送超时";return false;
  }
  bool stop(bool retry=false){
    if(!zero_owed_)return true;
    if(stop_failed_&&!retry){
      out_<<"停止发送未确认，请先按空格重试，或 E 急停。\n";return false;
    }
    const auto s=state();
    if(!s.connected||!s.owned||s.source!=2){stop_failed_=true;return false;}
    // Submit zero promptly, but never assume the SDK orders mixed calls.
    // If the previous nonzero write is unresolved, send a trailing zero after
    // it retires before permitting any new motion or posture command.
    const bool trailing=pending_move_&&!pending_move_->read().first;
    auto zero=[this]{
      // An earlier zero may still be in the SDK. Retire that write before
      // starting another, so repeated space presses cannot build a queue.
      if(pending_zero_&&!pending_zero_->read().first){
        if(!waitMotionWrite(pending_zero_,true))return false;
      }
      auto result=std::make_shared<WriteResult>();
      pending_zero_=result;
      const auto e=sdk_->Move(0,0,0,0,[result](const auto&e,std::size_t){result->finish(e);});
      if(e){result->finish(e);write_error_=e.message();return false;}
      return waitMotionWrite(result,true);
    };
    if(!zero()||(trailing&&(!waitMotionWrite(pending_move_,false)||!zero()))){
      stop_failed_=true;
      out_<<"\n停止发送失败："<<write_error_<<"；空格重试 / E 急停\n";return false;
    }
    pending_move_.reset();pending_zero_.reset();zero_owed_=false;stop_failed_=false;
    out_<<"零速指令发送完成（仅写入，不代表实机已停稳）\n";return true;
  }
  void move(){
    // Snapshot first, then sample time. Unspecified argument evaluation order
    // must not turn a just-arrived healthy state into a "future" timestamp.
    const auto initial=state();const auto why=movementDeny(initial,monotonic());
    if(!why.empty()){out_<<why<<'\n';return;}
    if(stop_failed_){out_<<"停止发送未确认，请先按空格重试，或 E 急停。\n";return;}
    if(initial.mode==3)
      out_<<"登阶 Move 的支持及比例以实机固件为准；不自动执行上下楼。\n";
    out_<<"\nW/S 前后  A/D 横移  J/L 转向  空格停止  Q 返回\n"
      <<"指令幅值 "<<options_.fraction*100<<"%（不是 m/s）；按键点动 300 ms。\n"
      <<"E 急停  +/- 调整幅值  I 状态  X 退出\n"<<std::flush;
    KeyboardIntent intent;auto last_send=Clock::now()-std::chrono::seconds(1);
    std::shared_ptr<WriteResult> pending_write;
    Velocity logged_velocity;bool logged_intent=false,log_completion=false;
    while(!quitting){
      const int k=terminal_.key(10);const double now=monotonic();
      if(k=='q'||k=='Q'){intent.stop();break;}
      if(k=='x'||k=='X'){quitting=1;break;}
      if(k=='e'||k=='E'){intent.stop();perform({Action::Estop});break;}
      if(k==' '){intent.stop();if(!stop(true))break;pending_write.reset();logged_intent=false;log_completion=false;}
      if(k=='i'||k=='I')show();
      if(k=='+'||k=='-'){intent.stop();if(!stop())break;pending_write.reset();
        logged_intent=false;log_completion=false;
        options_.fraction=std::max(.05f,std::min(1.f,options_.fraction+(k=='+'?.05f:-.05f)));
        out_<<"指令幅值 "<<options_.fraction*100<<"%\n";}
      if(k>=0&&keyVelocity(static_cast<char>(k),options_.fraction).nonzero())
        intent.key(static_cast<char>(k),options_.fraction,now);
      const auto write=pending_write?pending_write->read():std::pair<bool,std::error_code>{true,{}};
      const auto s=state();const auto denied=movementDeny(s,monotonic());
      if(write.second||!denied.empty()){
        intent.stop();stop();out_<<"\n"<<(write.second?"Move 发送失败："+write.second.message():denied)<<'\n';break;
      }
      if(write.first&&log_completion){
        out_<<"Move 发送完成（仅写入，不代表实际运动）\n";log_completion=false;
      }
      if(!write.first&&Clock::now()-last_send>std::chrono::milliseconds(500)){
        intent.stop();stop();out_<<"\nMove 写入超时，已停止继续发送\n";break;
      }
      const auto v=intent.sample(now);
      if(!v.nonzero()){if(!stop())break;pending_write.reset();logged_intent=false;log_completion=false;continue;}
      if(write.first&&Clock::now()-last_send>=std::chrono::milliseconds(50)){
        if(quitting)break;
        if(!logged_intent||v.lateral!=logged_velocity.lateral||v.forward!=logged_velocity.forward||v.yaw!=logged_velocity.yaw){
          const auto flags=out_.flags();const auto precision=out_.precision();
          out_<<std::setprecision(9)<<"Move 指令（比例）：left_right="<<v.lateral
            <<", forward_back="<<v.forward<<", yaw="<<v.yaw<<'\n';
          out_.flags(flags);out_.precision(precision);
          logged_velocity=v;logged_intent=true;log_completion=true;
        }
        // Set before calling: even an ambiguous write failure owes a zero.
        zero_owed_=true;pending_write=std::make_shared<WriteResult>();pending_move_=pending_write;
        const auto e=sdk_->Move(v.lateral,v.forward,v.yaw,0,
          [written=pending_write](const auto&e,std::size_t){written->finish(e);});
        last_send=Clock::now();
        if(e){
          // A rejected API call need not invoke WriteHandler. It is already
          // retired, so a successful zero must not wait forever for it.
          pending_write->finish(e);
          stop();out_<<"Move 发送失败：" <<e.message()<<'\n';break;
        }
      }
    }
    if(!stop_failed_)stop();
  }
  void shutdown()noexcept{
    if(!sdk_)return;
    try{
      stop(true);const auto s=state();bool cleanup=false;
      {std::lock_guard<std::mutex>lock(cache_->mutex);cleanup=cache_->cleanup_control_owed;}
      if(s.connected&&cleanup&&s.source!=1){
        // Includes a successful Take ACK whose 1 Hz state is still delayed.
        // Receipt is not physical stopping, nor proof of a released SDK role.
        const auto release=sdk_->ReleaseControl(1000);
        if(release)err_<<"释放控制权未确认：" <<release.message()<<'\n';
      }
      if(zero_owed_)err_<<"停止指令未确认，请使用实机急停检查；不会恢复旧移动。\n";
      const auto disconnected=sdk_->Disconnect(true);
      if(disconnected)err_<<"断开连接未确认："<<disconnected.message()<<'\n';
      sdk_.reset();
    }catch(...){err_<<"退出清理失败，请检查实机并使用急停。\n";}
  }
  Options options_;ControlInput&terminal_;std::shared_ptr<Cache>cache_;
  std::ostream&out_;std::ostream&err_;std::function<void(State)>observer_;
  std::unique_ptr<robot_sdk::SDKClient>sdk_;
  std::shared_ptr<WriteResult>pending_move_,pending_zero_;
  std::string write_error_;
  bool zero_owed_=false,stop_failed_=false;int selected_mode_=1;
};
