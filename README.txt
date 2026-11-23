g++ -std=c++17 -pthread \
    main.cpp \
    sgp4_tracking.cpp \
    conscan.cpp \
    SGP4.cpp \
    -o ground_host


./ground_host



Download TLE file in 2LE format:
curl -o TLE.txt "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=2LE"
Insert NORAD number (e.g 25544 for ISS)
