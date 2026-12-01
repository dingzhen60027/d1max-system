// Independent terminal frontend; shared SDK control lives in the engine.
#include "manual_control_engine.hpp"
static void signalHandler(int){quitting=1;}
class Terminal:public ControlInput {
public:
  Terminal(){
    if(!isatty(STDIN_FILENO))throw std::runtime_error("请在交互终端运行，不能通过管道发送运动按键");
    if(tcgetattr(STDIN_FILENO,&saved_)!=0)throw std::runtime_error("无法读取终端");
    auto raw=saved_;raw.c_lflag&=~(ICANON|ECHO|IEXTEN);raw.c_iflag&=~(IXON|IXOFF);
    raw.c_cc[VMIN]=0;raw.c_cc[VTIME]=0;
    if(tcsetattr(STDIN_FILENO,TCSAFLUSH,&raw)!=0)throw std::runtime_error("无法设置终端");
    changed_=true;
    control_fd_=isatty(STDOUT_FILENO)?STDOUT_FILENO:isatty(STDERR_FILENO)?STDERR_FILENO:STDIN_FILENO;
    constexpr char enable[]="\033[?2004h";
    ssize_t enabled;
    do {enabled=::write(control_fd_,enable,sizeof(enable)-1);}while(enabled<0&&errno==EINTR);
    if(enabled!=static_cast<ssize_t>(sizeof(enable)-1)){
      tcsetattr(STDIN_FILENO,TCSANOW,&saved_);changed_=false;
      throw std::runtime_error("无法启用终端粘贴保护，请在正常交互终端运行");
    }
  }
  ~Terminal(){
    if(changed_){
      tcsetattr(STDIN_FILENO,TCSANOW,&saved_);
      constexpr char disable[]="\033[?2004l";
      const auto disabled=::write(control_fd_,disable,sizeof(disable)-1);
      (void)disabled;
    }
  }
  int key(int timeout=50)override{
    pollfd p{STDIN_FILENO,POLLIN,0};const int rc=poll(&p,1,timeout);
    if(rc<0&&errno!=EINTR)quitting=1;
    if(rc>0&&(p.revents&(POLLHUP|POLLERR|POLLNVAL)))quitting=1;
    char c=0;
    if(rc>0&&(p.revents&POLLIN)&&read(STDIN_FILENO,&c,1)==1){
      return decoder_.feed(c,monotonic());
    }
    return -1;
  }
private:termios saved_{};bool changed_=false;int control_fd_=STDOUT_FILENO;TerminalKeyDecoder decoder_;
};
static void help(){
  std::cout<<"D1 Max SDK 手动控制（不依赖 ROS）\n"
    <<"用法：./remote.sh [--ip 192.168.168.168] [--port 8081] [--power 0.10]\n"
    <<"连接后申请一次控制权；先选待用模式，再选姿态。选择站立才应用模式。\n"
    <<"移动：W/S 前后，A/D 左右平移，J/L 左右旋转；空格停止，Q 返回。\n"
    <<"按键是 300 ms 点动，按住依赖终端重复按键；Move 参数是比例，不是 m/s。\n"
    <<"SDK 最新 Move 保持 1 秒；应用写入等待窗口为 500 ms，超时不重放旧移动。\n"
    <<"E 软件急停；R 显式解除软件急停；X 或 Ctrl+C 退出。\n"
    <<"移动退出发送零指令；发送完成不代表实机已停稳。\n"
    <<"程序退出释放控制权，不自动卧倒、不自动重连。\n";
}
int main(int argc,char**argv){
  try{
    Options options;
    for(int i=1;i<argc;++i){
      const std::string arg=argv[i];if(arg=="--help"||arg=="-h"){help();return 0;}
      if(i+1==argc)throw std::runtime_error("参数缺少值："+arg);
      const std::string value=argv[++i];
      if(arg=="--ip")options.ip=value;
      else if(arg=="--port"){
        std::size_t used=0;const int port=std::stoi(value,&used);
        if(used!=value.size()||port<1||port>65535)throw std::runtime_error("端口不合法");
        options.port=std::to_string(port);
      }else if(arg=="--power"){
        std::size_t used=0;options.fraction=std::stof(value,&used);
        if(used!=value.size()||!std::isfinite(options.fraction)||options.fraction<=0||options.fraction>1)
          throw std::runtime_error("--power 范围为 (0,1]");
      }else if(arg=="--transition-timeout"){
        std::size_t used=0;options.transition_timeout=std::stod(value,&used);
        if(used!=value.size()||!std::isfinite(options.transition_timeout)||options.transition_timeout<3||options.transition_timeout>60)
          throw std::runtime_error("状态等待范围 3～60 秒");
      }
      else throw std::runtime_error("未知参数："+arg);
    }
    if(options.ip.empty())throw std::runtime_error("IP 或主机名不能为空");
    for(const int signal:{SIGINT,SIGTERM,SIGHUP,SIGQUIT,SIGTSTP,SIGPIPE})std::signal(signal,signalHandler);
    Terminal terminal;
    if(quitting)return 0;
    SessionLock exclusive;Console console(options,terminal);
    if(!console.connect())return 1;
    console.run();
  }catch(const std::exception&e){std::cerr<<"\n"<<e.what()<<'\n';return 1;}
  return 0;
}
