#include "human_input/pico_buffer.hpp"
#include <Eigen/Geometry>
#include <cassert>
#include <cmath>
#include <iostream>
using human_input::PicoBuffer;
constexpr uint64_t origin=10'000'000'000ULL, device=1'000'000'000'000ULL;
auto raw(int ms,double x=0,double angle=0) {
  auto m=std::make_shared<PicoBuffer::Raw>();
  m->stream_id="stream";m->sequence=ms+1;m->sample_timestamp_ns=origin+ms*1'000'000ULL;
  m->sdk_timestamp_ns=device+ms*1'000'000ULL;
  for(int i=0;i<24;++i){m->joint_poses[7*i]=x;m->joint_poses[7*i+5]=std::sin(angle/2);m->joint_poses[7*i+6]=std::cos(angle/2);}
  return m;
}
void feed(PicoBuffer& b,int first,int last,double x=0,double angle=0){for(int t=first;t<=last;t+=10)b.append(raw(t,x,angle));}
auto sample(PicoBuffer& b,int ms){return b.sample(origin+ms*1'000'000ULL);}
int main(){
  human_input::PicoBufferConfig direct;direct.direct_resume=true;
  {
    auto cfg=direct;cfg.latest_frame=true;
    PicoBuffer latest(cfg);
    latest.append(raw(0));
    auto first=sample(latest,1);
    assert(first&&first->body.sequence==1&&latest.status().at("delay_ms")==0);
    latest.accept();
    auto grip=std::make_shared<PicoBuffer::Vr>();
    grip->stream_id="stream";grip->sequence=1;grip->sample_timestamp_ns=device+18'000'000;
    grip->left_trigger=.7f;latest.append(grip);
    latest.append(raw(10,.01));latest.append(raw(18,.02));latest.append(raw(12,.03));
    auto newest=sample(latest,20);
    assert(newest&&newest->body.sequence==19&&newest->body.joint_poses[0]==.02);
    assert(newest->controls&&newest->controls->left_trigger==.7f);
    assert(newest->provenance.at("upper_sequence")==19&&newest->provenance.at("alpha")==0);
    assert(latest.status().at("queued_frames")==1&&latest.status().at("sample_input_age_ms")==2);
    latest.accept();
    assert(!sample(latest,40)); // Never solve the same raw packet twice.
    latest.append(raw(58,.03));
    auto short_gap=sample(latest,60);
    assert(short_gap&&short_gap->direct_resume&&!short_gap->reanchor);
    latest.accept();
    assert(!sample(latest,80));latest.append(raw(99,.5));
    auto jump=sample(latest,100);
    assert(jump&&jump->reanchor&&jump->direct_resume);
    latest.accept();
    assert(!sample(latest,120));assert(!sample(latest,360));
    latest.append(raw(380,.51));
    auto reconnect=sample(latest,380);
    assert(reconnect&&reconnect->reanchor&&reconnect->direct_resume&&!reconnect->controls);
    latest.accept();
    latest.append(raw(630,.52));  // No solver tick during the outage.
    auto stalled=sample(latest,630);
    assert(stalled&&stalled->reanchor&&stalled->direct_resume);
    latest.accept();
    latest.append(raw(640));assert(sample(latest,640));latest.reject();
    latest.append(raw(660));assert(!sample(latest,660));
    assert(latest.status().at("manual_resume_required")==true);
    latest.resume();auto retry=sample(latest,660);
    assert(retry&&!retry->direct_resume);latest.accept();
    auto switched=raw(680);switched->stream_id="new";switched->sequence=1;latest.append(switched);
    auto attached=sample(latest,680);
    assert(attached&&attached->reanchor&&attached->direct_resume&&!attached->controls);
    assert(!latest.status().at("manual_resume_required").get<bool>());
    latest.accept();
    PicoBuffer stale(cfg);stale.append(raw(1));
    assert(!sample(stale,102));

    // A large forward jump, rollback, body clock reset or SDK fallback must
    // consume the first fresh packet immediately, even without a missing tick.
    PicoBuffer clock(cfg);
    clock.append(raw(0));assert(sample(clock,0));clock.accept();
    for(int t:{20,40,60,80,100}){
      auto f=raw(t,2.,1.5);
      if(t==20)f->sdk_timestamp_ns+=440'440'940'000ULL;
      if(t==80)f->sdk_timestamp_ns=0;
      f->body_timestamp_ns=t==60?1:t;
      clock.append(f);
      if(t==40){
        auto old=std::make_shared<PicoBuffer::Vr>(*grip);
        old->sample_timestamp_ns+=440'440'940'000ULL;old->read_timestamp_ns=origin+20'000'000;
        clock.append(old);
        auto fresh=std::make_shared<PicoBuffer::Vr>(*grip);
        fresh->sequence=2;fresh->sample_timestamp_ns=f->sdk_timestamp_ns;fresh->read_timestamp_ns=f->sample_timestamp_ns;
        clock.append(fresh);
      }
      auto next=sample(clock,t);
      assert(next&&next->reanchor&&next->direct_resume&&next->body.sequence==f->sequence);
      if(t==40)assert(next->controls&&next->controls->sequence==2);
      assert(clock.status().at("clock_resets")==t/20&&clock.status().at("sample_input_age_ms")==0);
      assert(clock.status().at("queued_frames")==1&&clock.status().at("manual_resume_required")==false);
      clock.accept();
    }
    clock.append(raw(110));clock.append(raw(120));
    auto live=sample(clock,120);assert(live&&!live->reanchor&&live->body.sequence==121);
    clock.reject();
    clock.append(switched);
    assert(!sample(clock,680)&&clock.status().at("manual_resume_required")==true);
    clock.resume();auto confirmed=sample(clock,680);
    assert(confirmed&&confirmed->reanchor&&!confirmed->direct_resume);clock.accept();
    clock.append(raw(700));
    assert(!clock.sample(origin+700'000'000,true)&&clock.status().at("phase")=="paused");
    clock.resume();auto after_pause=sample(clock,700);
    assert(after_pause&&after_pause->reanchor&&!after_pause->direct_resume);
  }
  // Missing input never adds a second delay or blends from a stale frame.
  // Sample the current delayed target with just 10 ms of lead.
  for(int missed:{1,2,6,10}){
    PicoBuffer b(direct);feed(b,0,30);assert(sample(b,60));b.accept();
    const int resume=80+20*missed;
    for(int t=80;t<resume;t+=20)assert(!sample(b,t));
    for(int t=40;t<=resume-30;t+=10)b.append(raw(t,t*.0008,t*.002));
    auto x=sample(b,resume);
    assert(x&&x->direct_resume&&!x->reanchor);
    assert(std::abs(x->body.joint_poses[0]-(resume-40)*.0008)<1e-9);
    assert(b.status().at("phase")=="playing");b.accept();
    feed(b,resume-20,resume+20,.1);
    auto next=sample(b,resume+20);assert(next&&!next->direct_resume);
  }
  // A discontinuity must reanchor. Explicit pause and failed solves retain
  // the intervention path, even when direct resume is enabled.
  PicoBuffer guarded(direct);feed(guarded,0,30);assert(sample(guarded,60));guarded.accept();
  assert(!sample(guarded,80));feed(guarded,40,100,.4);
  auto jump_back=sample(guarded,100);
  assert(jump_back&&jump_back->reanchor&&jump_back->direct_resume);guarded.accept();
  assert(!guarded.sample(origin+120'000'000,true));guarded.resume();
  feed(guarded,110,140,.406);auto resumed_pause=sample(guarded,140);
  assert(resumed_pause&&!resumed_pause->direct_resume&&guarded.status().at("phase")=="recovering");
  guarded.reject();assert(!sample(guarded,140));
  assert(guarded.status().at("manual_resume_required")==true);
  guarded.resume();auto confirmed=sample(guarded,140);
  assert(confirmed&&!confirmed->direct_resume);
  // Profiles with direct_resume disabled keep the full refill and blend.
  // Two 50 Hz ticks of input cover startup. A burst that exhausts the
  // buffer must freeze playback until the full 20 ms recovery lead returns.
  PicoBuffer live;feed(live,0,30);
  assert(!sample(live,39));
  auto start=sample(live,40);assert(start&&start->provenance.at("source_target_ns")==device);
  live.accept();
  assert(!sample(live,80));
  feed(live,40,70);assert(!sample(live,100));
  assert(live.status().at("phase")=="refilling");
  feed(live,80,100);auto resumed=sample(live,120);assert(resumed);
  assert(resumed->provenance.at("source_target_ns")==device+80'000'000);
  assert(live.status().at("phase")=="recovering");
  live.accept();
  // Once blending, just 10 ms of lead still brackets the delayed pose.
  for(int t=140;t<=420;t+=20){live.append(raw(t-30));assert(sample(live,t));live.accept();}
  assert(live.status().at("phase")=="playing"&&live.status().at("underflow_events")==1);
  // Source time rather than burst arrival determines the interpolated pose.
  human_input::PicoBufferConfig strict;strict.auto_resume_after_outage=false;strict.delay_ms=150;
  PicoBuffer b(strict);
  for(int t=0;t<=300;t+=10){auto f=raw(t,t*.001,t*.001);if(t>=100&&t<=180)f->sample_timestamp_ns=origin+180'000'000;b.append(f);}
  auto s=sample(b,305);assert(s);
  assert(std::abs(s->body.joint_poses[0]-.155)<1e-9);
  assert(std::abs(s->body.joint_poses[5]-std::sin(.155/2))<1e-9);
  assert(s->provenance.at("lower_sequence")==151&&s->provenance.at("upper_sequence")==161);
  // No extrapolation, no fabricated default while filling or disconnected.
  PicoBuffer empty;assert(!sample(empty,100));
  assert(!sample(b,600));assert(b.status().at("holding")==true);
  assert(!sample(b,700));
  // Small recovery is gradual; first output equals held pose, then rate bounded.
  feed(b,600,850,.20,.20);auto first=sample(b,850);assert(first);
  assert(std::abs(first->body.joint_poses[0]-.155)<1e-9);
  double previous=first->body.joint_poses[0];
  for(int t=870;t<=1250;t+=20){feed(b,t-10,t,.20,.20);auto out=sample(b,t);assert(out);assert(std::abs(out->body.joint_poses[0]-previous)<=.01000001);previous=out->body.joint_poses[0];}
  assert(b.status().at("phase")=="playing");assert(std::abs(previous-.2)<1e-9);
  // Large recovery latches until an explicit resume, even if the user moves back.
  assert(!sample(b,1500));feed(b,1500,1750,1.2);assert(!sample(b,1750));
  assert(b.status().at("manual_resume_required")==true);
  feed(b,1760,2000,.2);assert(!sample(b,2000));
  b.resume();assert(sample(b,2000));
  // Quaternion sign changes cannot create a half-turn.
  PicoBuffer sign(direct);feed(sign,0,200);
  auto negative=raw(210);for(int i=0;i<24;++i)negative->joint_poses[7*i+6]=-1;
  sign.append(negative);auto same=sample(sign,245);assert(same);assert(std::abs(same->body.joint_poses[6]-1)<1e-9);
  // Duplicate, invalid, and out-of-order frames never replace accepted history.
  auto invalid=raw(220);invalid->joint_poses[0]=NAN;sign.append(invalid);sign.append(raw(100));sign.append(negative);
  assert(sign.status().at("rejected_frames")==3);
  // Buffered mode also reanchors automatically after a source change.
  sign.accept();
  for(int t=400;t<=650;t+=10){auto reset=raw(t);reset->stream_id="new";sign.append(reset);}
  auto changed=sample(sign,650);
  assert(changed&&changed->reanchor&&changed->direct_resume);
  assert(sign.status().at("manual_resume_required")==false);
  // Real source gaps cannot be bridged by interpolation, even with later data.
  PicoBuffer gap;feed(gap,0,200);gap.append(raw(500));assert(!sample(gap,450));
  // Grip interpolation uses the same source target as body, independent of buttons.
  PicoBuffer hands;feed(hands,0,300);
  for(int t=0;t<=300;t+=10){auto v=std::make_shared<PicoBuffer::Vr>();v->stream_id="stream";v->sequence=t+1;v->sample_timestamp_ns=device+t*1'000'000ULL;v->left_trigger=t*.001;v->left_valid=v->right_valid=true;hands.append(v);}
  auto h=sample(hands,305);assert(h&&h->controls);assert(std::abs(h->controls->left_trigger-.265)<1e-6);
  assert(!hands.sample(origin+400'000'000,true));hands.resume();feed(hands,310,600);assert(sample(hands,600));
  // Memory is bounded even if the solver is inactive for many seconds.
  PicoBuffer bounded;feed(bounded,0,5000);assert(bounded.status().at("queued_frames").get<int>()<=101);
  // Missing SDK timestamp falls back explicitly to local reception, not zero.
  PicoBuffer fallback;for(int t=0;t<=300;t+=10){auto f=raw(t);f->sdk_timestamp_ns=0;fallback.append(f);}
  assert(sample(fallback,300));assert(fallback.status().at("clock")=="host_receive");
  // A failed robot solve must return to the last accepted, not last proposed input.
  PicoBuffer failed;feed(failed,0,300);assert(sample(failed,300));failed.accept();
  feed(failed,310,600,.1);assert(sample(failed,600));failed.reject();
  assert(!sample(failed,600));failed.resume();auto retry=sample(failed,600);assert(retry);
  assert(std::abs(retry->body.joint_poses[0])<1e-12);
  // Body sample clock can stall while headset packets continue.
  PicoBuffer stale;
  for(int t=0;t<=300;t+=10){auto f=raw(t);f->body_timestamp_ns=100+t;stale.append(f);}
  assert(sample(stale,300));
  for(int t=310;t<=650;t+=10){auto f=raw(t);f->body_timestamp_ns=400;stale.append(f);}
  assert(!sample(stale,650));
  PicoBuffer jump(strict);feed(jump,0,300);assert(sample(jump,300));jump.accept();
  auto jumped=raw(310);jumped->sdk_timestamp_ns+=10'000'000'000ULL;jump.append(jumped);
  assert(jump.status().at("manual_resume_required")==true);
  // Sustained loss clears old inputs exactly once, retains the accepted target,
  // and asks the caller to reanchor only after a new delayed segment is ready.
  PicoBuffer refill(direct);feed(refill,0,300);assert(sample(refill,300));refill.accept();
  assert(!sample(refill,500));assert(!sample(refill,760));
  assert(refill.status().at("queued_frames")==0);
  assert(refill.status().at("outage_refills")==1);
  assert(!sample(refill,780));assert(!sample(refill,800));
  feed(refill,810,840,.1);assert(!sample(refill,840));
  feed(refill,850,1080,.1);auto fresh=sample(refill,1080);assert(fresh&&fresh->reanchor&&fresh->direct_resume);
  assert(std::abs(fresh->body.joint_poses[0]-.1)<1e-9);
  assert(fresh->provenance.at("lower_sequence").get<int>()>=811);
  refill.accept();feed(refill,1090,1100,.1);fresh=sample(refill,1100);
  assert(fresh&&!fresh->reanchor);assert(refill.status().at("outage_refills")==1);
  // Large movement after sustained loss resumes without a button, but requests
  // aligned blending so that translation/yaw during the outage is discarded.
  PicoBuffer automatic;feed(automatic,0,300);assert(sample(automatic,300));automatic.accept();
  assert(!sample(automatic,500));assert(!sample(automatic,760));
  feed(automatic,810,1080,2.,1.5);fresh=sample(automatic,1080);
  assert(fresh&&fresh->reanchor);assert(!automatic.status().at("manual_resume_required").get<bool>());
  assert(fresh->provenance.at("body_recovery")=="alignment");
  automatic.accept();
  // A large change after a shorter loss must also reanchor, without waiting
  // for the sustained-loss queue reset.
  PicoBuffer short_auto;feed(short_auto,0,300);assert(sample(short_auto,300));short_auto.accept();
  assert(!sample(short_auto,500));feed(short_auto,510,700,2.,1.5);fresh=sample(short_auto,700);
  assert(fresh&&fresh->reanchor);assert(short_auto.status().at("outage_refills")==0);
  // Explicit pause, a frozen body clock, and invalid frames never auto-resume.
  assert(!short_auto.sample(origin+720'000'000,true));
  // A brief underrun retains the existing recovery instead of discarding motion.
  PicoBuffer brief;feed(brief,0,300);assert(sample(brief,300));brief.accept();
  assert(!sample(brief,500));feed(brief,510,700,.1);fresh=sample(brief,700);
  assert(fresh&&!fresh->reanchor);assert(brief.status().at("outage_refills")==0);
  // Startup behind a 758 ms network backlog must not permanently add that
  // backlog to the default 40 ms delay after the connection catches up.
  PicoBuffer clock;
  for(int t=0;t<=300;t+=10){
    auto f=raw(t,t*.0001);f->sample_timestamp_ns+=758'000'000;
    clock.append(f);
  }
  auto c=sample(clock,1058);assert(c);clock.accept();
  for(int t=310;t<=1050;t+=10){
    auto f=raw(t,t*.0001);f->sample_timestamp_ns=origin+1'058'000'000;
    clock.append(f);
  }
  uint64_t previous_target=c->provenance.at("source_target_ns");
  for(int t=1060;t<=19000;t+=10){
    clock.append(raw(t,t*.0001));
    if(t%20)continue;
    c=sample(clock,t);assert(c);clock.accept();
    const uint64_t target=c->provenance.at("source_target_ns");
    // Continuous playback: no backwards cursor or jump over accumulated motion.
    assert(target>previous_target&&target-previous_target<=21'000'001);
    previous_target=target;
  }
  const double receive=c->provenance.at("lower_receive_ns").get<double>()+
    c->provenance.at("alpha").get<double>()*
    (c->provenance.at("upper_receive_ns").get<double>()-c->provenance.at("lower_receive_ns").get<double>());
  assert(std::abs((c->target_ns-receive)/1e6-40)<1);
  // Both signs of gradual SDK clock drift converge without a reset or hold.
  for(int direction:{-1,1}){
    PicoBuffer drift;
    for(int t=0;t<=12000;t+=10){
      auto f=raw(t);f->sdk_timestamp_ns+=int64_t(direction)*t*5'000;
      drift.append(f);
      if(t<160||t%20)continue;
      auto out=sample(drift,t);assert(out);drift.accept();
      if(t>2000)assert(std::abs(drift.status().at("sample_input_age_ms").get<double>()-40)<10);
    }
    assert(drift.status().at("clock_resets")==0);
    assert(drift.status().at("underflow_events")==0);
  }
  // Repeated ordered network bursts below the buffer budget must not steer
  // the clock estimate or change the source playback cadence.
  PicoBuffer jitter(strict);int next=0,arrival=0;
  for(int now=0;now<=5000;now+=10){
    while(next<=now){
      const int due=std::max(arrival,next+(next%500>=200&&next%500<300?80:0));
      if(due>now)break;
      auto f=raw(next);f->sample_timestamp_ns=origin+due*1'000'000ULL;
      jitter.append(f);arrival=due;next+=10;
    }
    if(now<160||now%20)continue;
    auto out=sample(jitter,now);assert(out);jitter.accept();
    assert(out->provenance.at("source_target_ns").get<uint64_t>()==device+(now-150)*1'000'000ULL);
    assert(jitter.status().at("clock_offset_error_ms")==0);
  }
  std::cout<<"PICO buffer interpolation, outage, recovery, gating, clock and grip checks passed\n";
}
