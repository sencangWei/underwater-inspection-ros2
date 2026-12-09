#include "RelativeStreamIngress.hpp"

#include <cassert>
#include <iostream>
#include <string>

using namespace okvis::stage2_relative;

int main(int argc, char** argv) {
  constexpr std::uint64_t base=1700000000000000000ULL;
  const auto line = [](auto ref, auto moving, auto available, auto first, auto last) {
    return std::to_string(ref)+" "+std::to_string(moving)+" "+std::to_string(available)+" "+
        std::to_string(first)+" "+std::to_string(last)+" 0.310287129e0 -1.35676458e-1";
  };
  Measurement parsed{};
  StreamIngress stream;
  const auto push = [&](const std::string& message, std::uint64_t received, const char* expected) {
    assert(std::string(stream.push(message, received, parsed)) == expected);
  };
  const auto valid=line(base+10,base+20,base+31,base+1,base+30);
  push("1 2 3 -18446744073709551615 2 0 0",base,"malformed");
  push("4 2 6 1 5 0 0",base,"malformed");
  push("1 2 6 1 5 2e999 0",base,"malformed");
  push(valid+" \n",base,"malformed");
  push(valid,0,"invalid_clock");
  push(valid,base+31+streamMaxTransportNs+1,"stale_on_receipt");
  push(line(base+10,base+20,base+maximumBracketNs+1,base+1,base+30),base,"clock_lead");
  push(valid,base+25,"queued");  // A clock tick can trail required source samples.
  assert(stream.drainReady(base+30).empty());
  const auto first=stream.drainReady(base+31);
  assert(first.size()==1 && first[0].receivedNs==base+25 && first[0].readyNs()==base+31);
  assert(first[0].measurement.referenceNs==base+10 && first[0].measurement.y<0);
  push(valid,base+33,"duplicate");
  push(line(base+2,base+4,base+11,base+1,base+10),base+38,"out_of_order");
  push(line(base+29,base+38,base+41,base+29,base+39),base+40,"shared_support");
  push(line(base+32,base+38,base+41,base+32,base+39),base+22,"clock_regressed");
  push(line(base+32,base+38,base+41,base+32,base+39),base+48,"queued");
  assert(stream.drainReady(base+47).empty());
  const auto late=stream.drainReady(base+48);
  assert(late.size()==1 && late[0].readyNs()==base+48);
  assert(late[0].expiredAt(base+49+streamMaxTransportNs) &&
         !late[0].expiredAt(base+48+streamMaxTransportNs));

  StreamIngress bounded;
  for(std::size_t i=0;i<=streamCapacity;++i) {
    const auto stamp=base+100+i*10;
    assert(std::string(bounded.push(line(stamp+1,stamp+3,stamp+4,stamp,stamp+3),stamp+4,parsed))
           == (i==streamCapacity ? "queue_full" : "queued"));
  }
  const auto batch=bounded.drainReady(base+100+streamCapacity*10+5);
  assert(batch.size()==streamCapacity &&
         batch.back().readyNs()==base+100+(streamCapacity-1)*10+4);
  assert(bounded.drainReady(base+1000).empty());

  unsetenv("STAGE2_RELATIVE_XY_MANIFEST");
  setenv("STAGE2_RELATIVE_XY_STREAM","1",1);
  setenv("STAGE2_RELATIVE_XY_MODE","off",1);
  const Replay off;
  assert(off.streaming && !off.enabled && off.measurements.empty());
  setenv("STAGE2_RELATIVE_XY_MODE","on",1);
  assert(Replay().enabled);
  setenv("STAGE2_RELATIVE_XY_MANIFEST","sentinel",1);
  try { (void)Replay(); assert(false); } catch (const std::runtime_error&) {}
  unsetenv("STAGE2_RELATIVE_XY_MANIFEST");
  unsetenv("STAGE2_RELATIVE_XY_MODE");
  try { (void)Replay(); assert(false); } catch (const std::runtime_error&) {}
  unsetenv("STAGE2_RELATIVE_XY_STREAM");
  assert(!Replay().streaming);
  if (argc == 2) {
    setenv("STAGE2_RELATIVE_XY_MODE","on",1);
    setenv("STAGE2_RELATIVE_XY_MANIFEST",argv[1],1);
    const Replay manifest;
    assert(!manifest.streaming && manifest.enabled && manifest.measurements.size()==1);
    assert(manifest.measurements.front().referenceNs==26738255428000ULL);
  }

  std::cout << "PASS stream exact ns, parser, shared-support, duplicate, clock gates, expiry and bounded FIFO\n";
}
