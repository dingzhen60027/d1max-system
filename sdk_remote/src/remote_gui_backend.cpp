#include "remote_gui_backend.hpp"
#include "manual_control_engine.hpp"
#include <condition_variable>
#include <optional>
#include <streambuf>

namespace {
enum class Op {Connect,Disconnect,Take,Release,Posture,Speed,Emergency,Recover,Jog,Stop,Shutdown};
struct Command {
  Command(Op operation,int a=0,int b=0,QString hostname={},quint64 press=0):op(operation),first(a),second(b),host(std::move(hostname)),generation(press){}
  Op op;int first=0,second=0;QString host;quint64 generation=0;
};
class LineBuffer final:public std::streambuf {
public:
  explicit LineBuffer(std::function<void(QString)>sink):sink_(std::move(sink)){}
protected:
  int_type overflow(int_type c)override{
    if(!traits_type::eq_int_type(c,traits_type::eof())){
      if(c=='\n')flushLine();else text_+=static_cast<char>(c);
      if(text_.size()>1024)flushLine();
    }
    return traits_type::not_eof(c);
  }
  int sync()override{flushLine();return 0;}
private:
  void flushLine(){if(!text_.empty()){sink_(QString::fromUtf8(text_.data(),int(text_.size())));text_.clear();}}
  std::function<void(QString)>sink_;std::string text_;
};
}

struct RemoteWorker::Impl final:ControlInput {
  explicit Impl(RemoteWorker*owner):q(owner){}
  RemoteWorker*q;
  mutable std::mutex mutex;
  std::condition_variable changed;
  std::optional<Command>pending;
  std::optional<bool>emergencyCompletion;
  bool disconnect=false,exit=false,estop=false,release=false,stop=false,cancel=false;
  bool connected=false,executing=false,moving=false,jogStopping=false;
  Op active=Op::Stop;
  struct Hold {char key;quint64 generation;double expires;};
  std::optional<Hold>held;
  quint64 latestGeneration=0,activeJogGeneration=0;
  double last_key=0;
  int power=10;

  void clearHeld(){
    // A held press may be waiting for the preceding loop's zero write. Its
    // cancellation must not be mistaken for completion of that older loop.
    if(held&&(!moving||held->generation!=activeJogGeneration))emit q->jogFinished(held->generation);
    held.reset();
  }

  void discardPending(){
    // A queued recovery still owes the UI a completion when Stop/Release
    // cancels it. These UI connections are queued, including caller-thread posts.
    if(pending&&pending->op==Op::Recover)emit q->emergencyOperationFinished(false);
    if(pending&&pending->op==Op::Posture)emit q->postureOperationFinished(pending->first,pending->second,false);
    pending.reset();
  }

  bool post(Command c){
    std::lock_guard<std::mutex>lock(mutex);
    if(exit)return false;
    switch(c.op){
      case Op::Shutdown:exit=true;[[fallthrough]];
      case Op::Disconnect:disconnect=true;discardPending();clearHeld();cancel=true;break;
      case Op::Emergency:estop=true;discardPending();clearHeld();cancel=true;break;
      case Op::Release:release=true;discardPending();clearHeld();cancel=true;break;
      case Op::Stop:
        if(!connected&&!executing)return true;
        stop=true;discardPending();clearHeld();cancel=true;break;
      case Op::Jog:{
        const auto generation=c.generation?c.generation:latestGeneration+1;
        if(generation<=latestGeneration)return false;
        latestGeneration=generation;
        if(!connected||(executing&&active!=Op::Stop)||pending||disconnect||estop||release||emergencyCompletion)return false;
        if(held&&(!moving||held->generation!=activeJogGeneration))emit q->jogFinished(held->generation);
        held=Hold{static_cast<char>(c.first),generation,monotonic()+.30};
        // A new direction replaces intent inside the running loop. During its
        // zero write, retain only this latest press for a later loop instead.
        if(moving&&!jogStopping&&!stop&&!cancel){activeJogGeneration=generation;last_key=0;}
        break;
      }
      default:
        // A button first releases its jog. Preserve the one intended action
        // even if that zero operation started between the two UI signals.
        if((executing&&active!=Op::Stop)||pending||disconnect||estop||release)return false;
        if(c.op!=Op::Connect&&!connected)return false;
        if(c.op==Op::Connect&&connected)return false;
        clearHeld();pending=std::move(c);cancel=moving;break;
    }
    changed.notify_all();return true;
  }
  void refresh(char key,quint64 generation){
    std::lock_guard<std::mutex>lock(mutex);
    const auto now=monotonic();
    if(held&&held->key==key&&(!generation||held->generation==generation)&&now<held->expires)
      held->expires=now+.30;
    changed.notify_all();
  }
  void releaseHeld(quint64 generation){
    std::lock_guard<std::mutex>lock(mutex);
    if(!held||held->generation!=generation)return;
    const bool running=moving&&activeJogGeneration==generation;
    clearHeld();
    if(running){stop=true;cancel=true;jogStopping=true;}
    changed.notify_all();
  }
  int key(int timeout=50)override{
    std::unique_lock<std::mutex>lock(mutex);
    changed.wait_for(lock,std::chrono::milliseconds(timeout));
    if(disconnect||exit)return 'x';
    if(estop){estop=false;emergencyCompletion=true;return 'e';}
    if(release||stop||cancel||pending||jogStopping){if(moving)jogStopping=true;return 'q';}
    const auto now=monotonic();
    if(moving){
      if(!held||now>=held->expires){clearHeld();jogStopping=true;return 'q';}
      if(now-last_key>=.045){last_key=now;return held->key;}
    }
    return -1;
  }
  bool cancelOperation()const override{
    std::lock_guard<std::mutex>lock(mutex);return cancel||disconnect||exit;
  }
  std::optional<Command>next(){
    std::lock_guard<std::mutex>lock(mutex);
    if(held&&monotonic()>=held->expires)clearHeld();
    auto take=[this](Op op){
      // A priority stop belongs to the old press. A newer live hold in its
      // bounded slot survives consumption and completion of this zero write.
      cancel=false;active=op;executing=true;
      return std::optional<Command>{{op,0,0,{}}};
    };
    if(exit)return take(Op::Shutdown);
    if(disconnect){disconnect=false;return take(Op::Disconnect);}
    if(estop){estop=false;emergencyCompletion=true;return take(Op::Emergency);}
    if(release){release=false;return take(Op::Release);}
    if(stop){stop=false;return take(Op::Stop);}
    if(pending){
      auto value=std::move(pending);pending.reset();cancel=false;active=value->op;
      if(active==Op::Recover)emergencyCompletion=false;
      executing=active!=Op::Jog;return value;
    }
    if(held){
      active=Op::Jog;executing=false;moving=true;jogStopping=false;
      activeJogGeneration=held->generation;last_key=0;
      return Command{Op::Jog,held->key,0,{},held->generation};
    }
    return {};
  }
  void mark(bool value,bool jog=false){
    std::lock_guard<std::mutex>lock(mutex);executing=value;moving=jog;
  }
  quint64 finishJog(){
    std::lock_guard<std::mutex>lock(mutex);
    const auto completed=activeJogGeneration;
    // Failure or expiry retires the press that ran. Only a different, still
    // fresh press received during stopping may start the next loop.
    if(held&&held->generation==completed)held.reset();
    moving=false;executing=false;jogStopping=false;activeJogGeneration=0;
    if(held&&monotonic()>=held->expires)clearHeld();
    changed.notify_all();return completed;
  }
  std::optional<bool>finishEmergency(){
    std::lock_guard<std::mutex>lock(mutex);
    auto completion=emergencyCompletion;emergencyCompletion.reset();return completion;
  }
  quint64 reset(){
    std::lock_guard<std::mutex>lock(mutex);
    const auto completed=activeJogGeneration;clearHeld();
    connected=false;executing=false;moving=false;jogStopping=false;activeJogGeneration=0;pending.reset();
    estop=false;release=false;stop=false;cancel=false;disconnect=false;
    emergencyCompletion.reset();return completed;
  }
};

RemoteWorker::RemoteWorker(QObject*parent):QThread(parent),d_(std::make_unique<Impl>(this)){}
RemoteWorker::~RemoteWorker(){shutdown();wait();}
void RemoteWorker::connectTo(QString host,int port){d_->post({Op::Connect,port,0,std::move(host)});}
void RemoteWorker::disconnectRobot(){d_->post({Op::Disconnect});}
void RemoteWorker::take(){d_->post({Op::Take});}
void RemoteWorker::release(){d_->post({Op::Release});}
void RemoteWorker::posture(int mode,int action){
  if(!d_->post({Op::Posture,mode,action}))emit postureOperationFinished(mode,action,false);
}
void RemoteWorker::speed(int level){d_->post({Op::Speed,level});}
void RemoteWorker::emergency(){if(!d_->post({Op::Emergency}))emit emergencyOperationFinished(true);}
void RemoteWorker::recover(){if(!d_->post({Op::Recover}))emit emergencyOperationFinished(false);}
void RemoteWorker::jog(QChar key,quint64 generation){
  if(!d_->post({Op::Jog,key.toLatin1(),0,{},generation})){
    emit logLine(QStringLiteral("移动请求未接收，请重新按住方向键"));
    emit jogFinished(generation);
  }
}
void RemoteWorker::heartbeat(QChar key,quint64 generation){d_->refresh(key.toLatin1(),generation);}
void RemoteWorker::releaseJog(quint64 generation){
  if(!generation)stopMotion();else d_->releaseHeld(generation);
}
void RemoteWorker::stopMotion(){d_->post({Op::Stop});}
void RemoteWorker::setPower(int value){std::lock_guard<std::mutex>lock(d_->mutex);d_->power=std::clamp(value,1,100);}
void RemoteWorker::shutdown(){d_->post({Op::Shutdown});}

void RemoteWorker::run(){
  LineBuffer buffer([this](QString text){emit logLine(std::move(text));});std::ostream log(&buffer);
  std::unique_ptr<SessionLock>lock;
  std::unique_ptr<Console>console;
  double last_state=0;
  auto notify=[this,&last_state](State s){
    const auto now=monotonic();
    if(now-last_state>=.10){last_state=now;emit robotState(s);}
  };
  auto close=[&]{
    emit operationBusy(true);emit connectionPhase(QStringLiteral("正在断开"),false,true);
    {std::lock_guard<std::mutex>guard(d_->mutex);d_->clearHeld();}
    console.reset();lock.reset();const auto completed=d_->reset();quitting=0;
    emit robotState(State{});if(completed)emit jogFinished(completed);emit operationBusy(false);
    emit connectionPhase(QStringLiteral("未连接"),false,false);
  };
  for(;;){
    try{
    const auto command=d_->next();
    if(command){
      const auto c=*command;
      if(c.op==Op::Shutdown){close();break;}
      if(c.op==Op::Disconnect){close();continue;}
      if(c.op==Op::Connect){
        d_->mark(true);emit operationBusy(true);emit connectionPhase(QStringLiteral("正在连接"),false,true);
        try{
          quitting=0;lock=std::make_unique<SessionLock>();
          Options options;options.ip=c.host.toStdString();options.port=std::to_string(c.first);
          {std::lock_guard<std::mutex>guard(d_->mutex);options.fraction=d_->power/100.f;}
          console=std::make_unique<Console>(options,*d_,log,log,notify);
          if(console->connect()){
            {std::lock_guard<std::mutex>guard(d_->mutex);d_->connected=true;}
            emit connectionPhase(QStringLiteral("已连接"),true,false);emit robotState(console->snapshot());
          }else close();
        }catch(const std::exception&e){emit logLine(QStringLiteral("SDK 连接失败：")+QString::fromUtf8(e.what()));close();}
        d_->mark(false);emit operationBusy(false);continue;
      }
      if(!console){
        d_->mark(false);emit operationBusy(false);emit logLine(QStringLiteral("请先连接机器狗"));
        if(const auto completion=d_->finishEmergency())emit emergencyOperationFinished(*completion);
        if(c.op==Op::Posture)emit postureOperationFinished(c.first,c.second,false);
        continue;
      }
      bool postureSuccess=false;
      if(c.op==Op::Jog){
        {std::lock_guard<std::mutex>guard(d_->mutex);console->setPower(d_->power/100.f);}
        console->jog();emit jogFinished(d_->finishJog());
      }else{
        d_->mark(true);if(c.op!=Op::Stop)emit operationBusy(true);
        switch(c.op){
          case Op::Take:
            if(console->request({Action::Take}))console->request({Action::Speed,1});
            break;
          case Op::Release:console->request({Action::Release});break;
          case Op::Posture:
            if(c.first>=1&&c.first<=3&&c.second>=int(Action::Stand)&&c.second<=int(Action::Lock))
              postureSuccess=console->requestPosture(c.first,static_cast<Action>(c.second));
            break;
          case Op::Speed:console->request({Action::Speed,c.first});break;
          case Op::Emergency:console->request({Action::Estop});break;
          case Op::Recover:console->request({Action::Recover});break;
          case Op::Stop:console->requestStop();break;
          default:break;
        }
        d_->mark(false);if(c.op!=Op::Stop)emit operationBusy(false);
      }
      emit robotState(console->snapshot());log.flush();
      if(c.op==Op::Posture)emit postureOperationFinished(c.first,c.second,postureSuccess);
      // The actual soft-state snapshot precedes completion. Stop/posture idle
      // messages cannot unlock a pending toggle, including E handled in a jog.
      if(const auto completion=d_->finishEmergency())emit emergencyOperationFinished(*completion);
    }else{
      if(console){
        const auto s=console->snapshot();
        if(!s.connected){emit logLine(QStringLiteral("SDK 连接已断开"));close();}
      }
      std::unique_lock<std::mutex>guard(d_->mutex);d_->changed.wait_for(guard,std::chrono::milliseconds(50));
    }
    }catch(const std::exception&e){emit logLine(QStringLiteral("SDK 操作异常：")+QString::fromUtf8(e.what()));close();}
    catch(...){emit logLine(QStringLiteral("SDK 操作异常，正在关闭连接"));close();}
  }
  log.flush();
}
