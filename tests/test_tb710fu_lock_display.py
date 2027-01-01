"""Exercise the production LED transaction and deadlines with simulated dual I2C."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


class LockDisplay(unittest.TestCase):
    def test_display_handoff(self):
        root = Path(__file__).resolve().parents[1] / "package/Tb710fuInput"
        bl = (root / "Tb710fuBacklightPm.cpp").read_text(encoding="utf8")
        def part(a, b):
            start = bl.index(a)
            return bl[start:bl.index(b, start)]

        src = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#define BL_LOG(...) ((void)0)
using IOLock = int;
using thread_call_param_t = void *;
using thread_call_t = void (*)(void *, void *);
enum { kMillisecondScale, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE,
       kIOClientPrivilegeConsoleUser, kIOReturnSuccess };
enum BlOp { kOpProbe, kOpPowerOff, kOpPowerOn, kOpSetLevel, kOpPanelLevel };
IOLock lockWord, *gBlLock = &lockWord;
bool off, locked, console = true, alloc = true, supported = true, gBlPanelLevelUncertain;
int gBlLastResult, failOn, failOff;
unsigned gBlSets, writes;
struct Engine { unsigned savedLevel, curLevel; } gEngines[2] = {{1200,1200},{1200,1200}};
uint64_t now, due;
thread_call_t callback;
uint64_t mach_absolute_time() { return now; }
void clock_interval_to_deadline(unsigned ms, int, uint64_t *when) { *when = now + ms; }
thread_call_t thread_call_allocate_with_options(thread_call_t f, void *, int, int) {
    return alloc ? f : nullptr;
}
void thread_call_enter1_delayed(thread_call_t f, void *p, uint64_t d) {
    assert(f && locked && d > now && uintptr_t(p) == d);
    due = d;
    callback = f;
}
void fire(uint64_t deadline) { assert(deadline <= now); callback(nullptr, (void *)deadline); }
IOLock *ensure_bl_lock() { return gBlLock; }
void IOLockLock(IOLock *) { assert(!locked); locked = true; }
void IOLockUnlock(IOLock *) { assert(locked); locked = false; }
int current_task() { return 1; }
struct IOUserClient { static int clientHasPrivilege(int, int) {
    assert(!locked); return console ? kIOReturnSuccess : -1;
} };
bool panel_level_supported() { return supported; }
bool tb710fu_backlight_is_off() { return off; }
constexpr unsigned TB710FU_SY7758_MAX_LEVEL = 4080;
unsigned tb710fu_backlight_clamp(unsigned v) { return v < 4080 ? v : 4080; }
int physical_backlight_op(BlOp op, unsigned level, bool strict=false) {
    assert(locked);
    ++writes;
    int *fail = op == kOpPowerOn ? &failOn : op == kOpPowerOff ? &failOff : nullptr;
    for (auto &e : gEngines) {
        if (level) e.savedLevel = level;
        e.curLevel = op == kOpPowerOff ? 0 : e.savedLevel;
        if (fail && *fail > 0) { --*fail; assert(strict); return -5; }
    }
    return 0;
}
"""
        src += part("enum LockDisplayStage", "static constexpr uint32_t kNativeLevelOff")
        src += part('extern "C" int tb710fu_lock_display_state(', 'extern "C" int tb710fu_lock_display_request(')
        a = bl.index('extern "C" int tb710fu_lock_display_request(')
        src += bl[a:bl.index("\n}", a)+2]
        src += r"""
void power(bool lit) {
    IOLockLock(gBlLock);
    assert(off == lit && !run_backlight_op(lit ? kOpPowerOn : kOpPowerOff, 0));
    off = !lit;
    IOLockUnlock(gBlLock);
}
void levels(unsigned actual, unsigned saved) {
    for (auto e : gEngines) assert(e.curLevel == actual && e.savedLevel == saved);
}
int main() {
    auto status = tb710fu_lock_display_state;
    auto request = [](int cmd, int id=1, int pid=400) {
        return tb710fu_lock_display_request(id*4+cmd, pid);
    };
    power(false); power(true); levels(1200,1200);
    assert(status()==0 && writes==2 && !callback);
    assert(request(3)==EINVAL && request(2,0)==EINVAL);
    console=false;
    assert(request(2)==EPERM);
    console=true; supported=false;
    assert(request(1)==ENXIO);
    supported=true; alloc=false;
    assert(request(2)==ENOMEM && status()==0 && writes==2);
    alloc=true;
    assert(!request(1) && status()==1 && !callback);
    now+=14100;
    power(false); levels(0,1200);
    assert(!request(1) && status()==1 && !callback);
    power(true); levels(0,1200);
    assert(status()==2 && !off && writes==3);
    auto old=due;
    now+=900;
    assert(!request(2) && due==old && request(1)==EBUSY);
    IOLockLock(gBlLock);
    assert(!set_panel_level_locked(1420)); levels(0,1420);
    assert(!run_backlight_op(kOpSetLevel,2000)); levels(0,2000);
    assert(!run_backlight_op(kOpPowerOn,0) && due==old && writes==3);
    IOLockUnlock(gBlLock);
    console=false;
    assert(request(0,1,401)==EBUSY && request(0,2)==EBUSY);
    now+=2300;
    assert(!request(0) && status()==0); levels(2000,2000);
    console=true;
    assert(!request(2,2) && due==now+4500 && !off);
    now=old; fire(old); levels(0,2000);
    assert(status()==2 && request(0,1)==EBUSY);
    now=due; fire(due); levels(2000,2000);
    assert(status()==0 && request(2)==EBUSY);
    now+=5000;
    assert(!request(2));
    power(false); now=due; fire(due); levels(0,2000);
    assert(status()==0 && off);
    assert(!request(1)); // willSleep arrived after parking
    power(true); levels(0,2000);
    assert(!request(0)); levels(2000,2000);
    assert(!request(1)); now+=45000; power(false); power(true);
    assert(status()==0); levels(2000,2000);
    assert(!request(1) && !request(0)); power(false); power(true); levels(2000,2000);
    failOff=1;
    assert(request(2)==EIO && status()==0); levels(2000,2000);
    failOn=2;
    assert(!request(2) && request(0)==EIO && status()==3);
    now=due; fire(due); assert(status()==3);
    now=due; fire(due); assert(status()==0); levels(2000,2000);
    failOn=1;
    assert(!request(2) && request(0)==EIO); power(false);
    now=due; fire(due); assert(status()==0 && off); levels(0,2000);
    power(true);
    failOn=4;
    assert(!request(2) && request(0)==EIO);
    for(int i=0;i<3;i++) { now=due; fire(due); }
    assert(status()==0 && gBlPanelLevelUncertain && request(2)==ENXIO);
    power(false); power(true); levels(2000,2000);
    assert(!locked);
    puts("PASS lock display wake, menu, timeout, ownership, power and I2C recovery");
}
"""
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "handoff.cpp"
            exe = path.with_suffix(".exe" if os.name == "nt" else ".out")
            path.write_text(src, encoding="utf8")
            cmd = shlex.split(os.getenv("CXX", "c++")) + shlex.split(os.getenv("CXXFLAGS", ""))
            subprocess.run([*cmd, "-std=c++17", "-UNDEBUG", str(path), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
