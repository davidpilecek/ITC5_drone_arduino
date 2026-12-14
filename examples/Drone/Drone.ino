#include <BenchYawControl.h>

constexpr bool enableRollControl = true;
constexpr bool enablePitchControl = true;
constexpr BenchYawMode yawMode = BenchYawMode::Rate; // Off, Heading, or Rate
constexpr char logNameFormat[] = "NEW%03u.CSV";

#define ITC_BENCH_SD_LOGGING 1  // 0 = run without SD, 1 = save each run to CSV
#define ITC_TOF_STARTUP_LOG 1  // TOFnnn.CSV accompanies NEWnnn.CSV.
#define ITC_BENCH_HEIGHT_SOURCE_CF 1  // ToF + barometer + IMU for preview and active height ADRC
#define ITC_BENCH_HEIGHT_CONTROL 0
#define ITC_BENCH_HEIGHT_PREVIEW 1  // Fly manual collective and log the equivalent height loop.
#define ITC_ATTITUDE_MAVLINK 1
// AUX low: rear-wheel-style differential prop drive. AUX high: normal flight.
#define ITC_REAR_DRIVE 0
constexpr uint32_t servoTravelUs = 2000000; // Open-loop travel allowance for the geared shafts.
#include <AdrcAttitudeBench.h>