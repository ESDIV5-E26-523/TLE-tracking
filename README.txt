Continous TLE tracking that extracts a TLE every 6 hours into orbital parameters ready for propagation via SGP4 library provided by David Vallado



todo: 
Conical scan correction
Differential correction



g++ -std=c++17 \
    main.cpp \
    sgp4_tracking.cpp \
    conscan.cpp \
    tle_updater.cpp \
    SGP4.cpp \
    -o groundstation \
    -pthread

./groundstation


Download TLE file in 2LE format:
curl -o TLE.txt "https://celestrak.org/NORAD/elements/gp.php?CATNR=54048&FORMAT=2LE"
Insert NORAD number (e.g 25544 for ISS), (geostationary example: 54048)
