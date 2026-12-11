// SimpleFOC code these boards never run, left out of the image at link time.
//
// CurrentSense::driverAlign() picks the phase check by driver type at run
// time, so the linker keeps the stepper and hybrid-stepper versions (~1.9 KB)
// although the boards only have a BLDCDriver6PWM. platformio.ini points those
// two functions at simplefocAlignUnused() below (-Wl,--defsym), and their
// code is then unreferenced and dropped. With a BLDC driver driverAlign()
// never calls them; if it ever did, it gets 0, which SimpleFOC treats as
// "alignment failed" (initFOC() fails), never a wrong result.

extern "C" int simplefocAlignUnused() { return 0; }
