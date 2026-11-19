

#include "host_state.hpp"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <fstream>
#include <string>
#include <chrono>   // Timing the tracking loop
#include <thread>   // Periodic waiting
#include <random>   // Simulated orbital corrections


#include "SGP4.h" // Include the SGP4 library header

constexpr double PI = 3.141592653589793;
constexpr double JD_SGP4_EPOCH = 2433281.5; // Julian Date for since December 31, 1949, 00:00 UT

// Orbital parameters at a fixed reference epoch.
// Angles in radians, mean motion in rad/min.

struct Orbit 
{
    char satnum[6]{}; // Satellite number


    double epochJD;     

    double i; // Inclination
    double Omega; // Right Ascension of Ascending Node
    double e; // Eccentricity
    double omega; // Argument of Perigee
    double M; // Mean Anomaly
    double n; // Mean Motion

    double Bstar; // B* drag term
    double ndot; // Preserved TLE field
    double nddot; // Preserved TLE field

};

// 1. Convert TLE to orbital parameters
bool parseTLE(const std::string& line1, const std::string& line2, Orbit& orbit) 
{
    if (line1.size() != 69 || line2.size() != 69 || line1[0] != '1' || line2[0] != '2' || line1.substr(2, 5) != line2.substr(2, 5)) 
        return false; // Invalid TLE format
    
    // Vallado's parser expects mutable character buffers, so we copy the strings into char arrays
    char a[130]{};
    char b[130]{};

    std::memcpy(a, line1.data(), line1.size());
    std::memcpy(b, line2.data(), line2.size());

    elsetrec rec{}; // Create an elsetrec structure to hold the orbital parameters

    double start = 0.0; // Placeholder for start time
    double stop = 0.0; // Placeholder for stop time
    double step = 0.0; // Placeholder for step size

    SGP4Funcs::twoline2rv(
        a, b,
        'c', 'm', 'i', 
        wgs72,
        start, stop, step, 
        rec // Output structure: Pass the elsetrec structure to be filled with orbital parameters
    );

        if (rec.error != 0 || rec.ephtype != 0)
        return false;


        // extract independent numerical parameters from the elsetrec structure into the Orbit struct
        std::memcpy(orbit.satnum, rec.satnumStr, 6);

        orbit.epochJD = rec.jdsatepoch + rec.jdsatepochF; // Julian Date of the epoch
        orbit.i = rec.inclo; // Inclination
        orbit.Omega = rec.nodeo; // Right Ascension of Ascending Node
        orbit.e = rec.ecco; // Eccentricity
        orbit.omega = rec.argpo; // Argument of Perigee
        orbit.M = rec.mo; // Mean Anomaly
        orbit.n = rec.no_kozai; // Mean Motion

        orbit.Bstar = rec.bstar; // B* drag term
        orbit.ndot = rec.ndot; // Preserved TLE field
        orbit.nddot = rec.nddot; // Preserved TLE field

        return true; // Successfully parsed TLE and extracted orbital parameters

}


// 2. Initialize SGP4 from orbital variables
   // not from TLE text, but from the extracted orbital parameters in the Orbit struct
bool initializeSGP4(const Orbit& orbit, elsetrec& model) 
{
    if (!std::isfinite(orbit.e) ||
        !std::isfinite(orbit.n) ||
        orbit.e < 0.0 || orbit.e >= 1.0 || // Eccentricity must be in [0, 1) because SGP4 does not support hyperbolic orbits
        orbit.n <= 0.0) // Mean motion must be positive
        return false; // Invalid orbital parameters

    elsetrec fresh{}; // Create a fresh elsetrec structure to hold the orbital parameters

    bool ok = SGP4Funcs::sgp4init(
        wgs72,
        'i',
        orbit.satnum,
        orbit.epochJD - JD_SGP4_EPOCH, // Days since J2000.0 epoch
        orbit.Bstar,
        orbit.ndot,
        orbit.nddot,
        orbit.e,
        orbit.omega,
        orbit.i,
        orbit.M,
        orbit.n,
        orbit.Omega,
        fresh // Output structure: Pass the elsetrec structure to be filled with orbital parameters
    );

    if (!ok || fresh.error != 0)
        return false; // Failed to initialize SGP4

    model = fresh;
    return true; // Successfully initialized SGP4 with orbital parameters


}


// 3. Propagate the orbit using SGP4 to a requested time in minutes
//    relative to the epoch of the orbit
bool propagate(const elsetrec& model, double minutesSinceEpoch, double r[3], double v[3])
{
    // SGP4 modifies its internal record.
    // Use a copy so each prediction starts from
    // the same initialized model.
    elsetrec working = model;

    return SGP4Funcs::sgp4(
        working,
        minutesSinceEpoch,
        r, v
    ) && working.error == 0; // Return true if propagation succeeded and no error occurred

}

struct lookAngles
{
    double azimuth;
    double elevation;
    double range;
};


// Convert SGP4 TEME position into ground-station az/el
lookAngles calculateAzEl(const double r[3], double jdut1)
{
    constexpr double latDeg = 57.014498;
    constexpr double lonDeg = 9.986854;
    constexpr double altKm = 0.001;

    const double lat = latDeg * PI / 180.0;
    const double lon = lonDeg * PI / 180.0;

    // 1. Convert TEME to ECEF using greenwich mean sidereal time
    // simplified model: approximating UTC as UT1, ignoring leap seconds

    const double gmst = SGP4Funcs::gstime_SGP4(jdut1); // julian date -> greenwich mean sidereal time in radians

    // 2. Convert TEME to ECEF (XYZ)
    const double x =  cos(gmst)*r[0] + sin(gmst)*r[1];
    const double y = -sin(gmst)*r[0] + cos(gmst)*r[1];
    const double z =  r[2];

    // Ground station coordinates in ECEF (WGS84)
    constexpr double a = 6378.137; // WGS84 equatorial radius in km
    constexpr double f = 1.0 / 298.257223563; // WGS84 flattening
    const double e2 = f * (2 - f); // Square

    const double N = a / sqrt(1.0 - e2*sin(lat)*sin(lat));

    const double xs = (N + altKm)*cos(lat)*cos(lon);
    const double ys = (N + altKm)*cos(lat)*sin(lon);
    const double zs = (N*(1.0-e2) + altKm)*sin(lat);

    // 3. Satelite position relative to ground station
    const double dx = x - xs;
    const double dy = y - ys;
    const double dz = z - zs;

    // 4. Convert to topocentric-horizon coordinates (ENU)
    const double east =  -sin(lon)*dx + cos(lon)*dy;
    const double north = -sin(lat)*cos(lon)*dx - sin(lat)*sin(lon)*dy + cos(lat)*dz;
    const double up = cos(lat)*cos(lon)*dx + cos(lat)*sin(lon)*dy + sin(lat)*dz;

    // 5. Calculate azimuth, elevation, and range
    double az = atan2(east, north) * 180.0 / PI; // Convert to degrees
    if (az < 0.0)
        az += 360.0; // If negative: add 360° to get a positive azimuth in [0, 360°]

    double el = atan2(up, sqrt(east*east + north*north)) * 180.0 / PI; // Convert to degrees

    double range = sqrt(east*east + north*north + up*up);


    return { az, el, range };

}


/* void applyRandomCorrection(Orbit& corrected, elsetrec& model,
                           std::mt19937& rng)
{
    // Random changes to the six orbital elements.
    std::uniform_real_distribution<double> random(-1.0, 1.0);

    auto delta = [&](double amplitude) {
        return random(rng) * amplitude;
    };

    // Start from the PREVIOUSLY corrected orbit.
    Orbit candidate = corrected;

    // Apply small random corrections.
    const double angleStep = 0.002 * PI / 180.0;

    candidate.i     += delta(angleStep);
    candidate.Omega += delta(angleStep);
    candidate.e     += delta(1e-7);
    candidate.omega += delta(angleStep);
    candidate.M     += delta(angleStep);
    candidate.n     += delta(1e-8);

    // Validate the candidate and initialize its SGP4 model.
    if (candidate.i < 0.0 || candidate.i > PI)
    {
        std::printf("Correction rejected\n");
        return;
    }

    elsetrec newModel{};

    if (!initializeSGP4(candidate, newModel))
    {
        std::printf("Correction rejected\n");
        return;
    }

    // Keep the new orbit and SGP4 model together.
    corrected = candidate;
    model = newModel;

    std::printf("\nOrbital correction applied\n");
    std::printf("  i     = %.8f rad\n", corrected.i);
    std::printf("  Omega = %.8f rad\n", corrected.Omega);
    std::printf("  e     = %.10f\n", corrected.e);
    std::printf("  omega = %.8f rad\n", corrected.omega);
    std::printf("  M     = %.8f rad\n", corrected.M);
    std::printf("  n     = %.10f rad/min\n\n", corrected.n);
} */

// Current UTC time as a Julian Date.
double currentJulianDate(){
        using namespace std::chrono;

    double unixSeconds = duration<double>(
        system_clock::now().time_since_epoch()
    ).count();

    return 2440587.5 + unixSeconds / 86400.0;
}


// Continously propagate the orbit and todo: apply corrections
void trackingTask(const Orbit& original) {
    using namespace std::chrono;

    constexpr int TRACK_INTERVAL_MS = 500; // 2Hz
    constexpr int CORRECTION_INTERVAL_MS = 15000; // 15 seconds

    // Persistent corrected orbit and SGP4 model
    Orbit corrected = original;
    elsetrec model{};

    if (!initializeSGP4(corrected, model)) {
        std::printf("Error initializing SGP4 for tracking.\n");
        return;
    }


    auto nextUpdate = steady_clock::now();
    double targetAz = 0.0;
    double targetEl = 0.0;

    while (true) {
                auto now = steady_clock::now();

        // Simulate new differential corrections periodically.
/*         if (now >= nextCorrection)
        {
            applyRandomCorrection(corrected, model, rng);

            nextCorrection = now
                + milliseconds(CORRECTION_INTERVAL_MS);
        } */

        // Current time relative to the ORIGINAL TLE epoch.
        // The reference epoch is kept unchanged by corrections.
        double jd = currentJulianDate();
        double minutesSinceEpoch =
            (jd - corrected.epochJD) * 1440.0;

        // Propagate the latest corrected orbit.
        double r[3], v[3];

        if (!propagate(model, minutesSinceEpoch, r, v))
        {
            std::printf("SGP4 propagation failed\n");
            break;
        }

        // Convert predicted position to azimuth/elevation.
        lookAngles angles = calculateAzEl(r, jd);

        // Update the target angles.
        targetAz = angles.azimuth;
        targetEl = angles.elevation;

        // Publish predicted direction for the command generator
        std::lock_guard<std::mutex> lock(pointingMutex);

        pointing.predictedAz = targetAz;
        pointing.predictedEl = targetEl;
        pointing.predictionValid = true;

        // debug
        std::printf(
            "t = %.3f min | AZ = %8.3f deg | "
            "EL = %8.3f deg | Range = %.1f km\n",
            minutesSinceEpoch,
            targetAz,
            targetEl,
            angles.range
        );

        // Future: Send calibrated targets to the Pico
        // when the satellite is above the elevation mask.

        // Wait until the next tracking update.
        nextUpdate += milliseconds(TRACK_INTERVAL_MS);
        std::this_thread::sleep_until(nextUpdate);

        // Avoid bursts of catch-up iterations if we fall behind.
        if (steady_clock::now() > nextUpdate)
            nextUpdate = steady_clock::now();
    }
    }


void runSgp4()
{
    // Receive TLE lines from a file
    std::ifstream TLEfile("tle.txt");

    std::string line1, line2;

    if (!std::getline(TLEfile, line1) || 
        !std::getline(TLEfile, line2))
    {
        std::printf("Error reading TLE from file.\n");
        return;
    }

    // Remove optional window line endings
    if (!line1.empty() && line1.back() == '\r') 
        line1.pop_back();
    if (!line2.empty() && line2.back() == '\r') 
        line2.pop_back();

    Orbit orbit{};

    if (!parseTLE(line1, line2, orbit))
    {
        std::printf("Error parsing TLE.\n");
        return;
    }

    // Start continuous tracking using the TLE-derived orbit.
    trackingTask(orbit);

    return;

/*     // Initialize the SGP4 propagator
    elsetrec model{};

    if (!initializeSGP4(orbit, model))
    {
        std::printf("Error initializing SGP4.\n");
        return 1;
    }

    std::printf("Inclination: %.6f rad\n", orbit.i);
    std::printf("RAAN:        %.6f rad\n", orbit.Omega);
    std::printf("Eccentricity: %.8f\n", orbit.e);
    std::printf("Arg. perigee: %.6f rad\n", orbit.omega);
    std::printf("Mean anomaly: %.6f rad\n", orbit.M);
    std::printf("Mean motion: %.8f rad/min\n", orbit.n);

    double r[3], v[3];

    // Propagate at 0, 5 and 10 minutes since epoch
    for (double t = 0; t <= 10; t += 5)
    {
        if (!propagate(model, t, r, v))
        {
            std::printf("Propagation failed\n");
            return 1;
        }

        // calculate Julian date of the propagation time
        double jd = orbit.epochJD + t / (24.0 * 60.0); // Convert minutes to days

        // convert sattelite position to into Az/el
        lookAngles angles = calculateAzEl(r, jd);


        std::printf(
            "\nt = %.1f min\n"
            "r = [%.3f, %.3f, %.3f] km\n"
            "v = [%.6f, %.6f, %.6f] km/s\n"
            "Azimuth:   %.3f deg\n"
            "Elevation: %.3f deg\n"
            "Range:     %.3f km\n",
            t,
            r[0], r[1], r[2],
            v[0], v[1], v[2],
            angles.azimuth, angles.elevation, angles.range
);
    }

    // 4. Demonstrate a future orbital correction.
    // This is only an example, not a DC solution.
    Orbit corrected = orbit;
    corrected.M += 0.01 * PI / 180.0; // Adjust mean anomaly by 0.01 deg

    // Reinitialize directly from the corrected variables.
    if (!initializeSGP4(corrected, model))
        return 1;

    if (!propagate(model, 10.0, r, v))
        return 1;

    std::printf(
        "\nAfter correction at t = 10 min:\n"
        "r = [%.3f, %.3f, %.3f] km\n",
        r[0], r[1], r[2]
    );

    return 0; */

}


