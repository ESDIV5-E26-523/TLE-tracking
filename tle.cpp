
#include <curl/curl.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

namespace {
constexpr int kNoradId = 25544;  // ISS: replace with satellite's NORAD ID
constexpr int kUpdateHours = 6;
constexpr const char* kTleFile = "TLE.txt";

struct Tle {
    std::string line1;
    std::string line2;
    double epochKey = 0.0; // year * 1000 + fractional day-of-year
};

size_t receiveData(char* data, size_t size, size_t count, void* user) {
    const size_t n = size * count;
    auto* output = static_cast<std::string*>(user);
    if (n > 16384 || output->size() > 16384 - n) return 0;
    output->append(data, n);
    return n;
}

bool downloadTle(int noradId, std::string& response) {
    CURL* curl = curl_easy_init();
    if (!curl) return false;
    const std::string url =
        "https://celestrak.org/NORAD/elements/gp.php?CATNR=" +
        std::to_string(noradId) + "&FORMAT=2LE";
    response.clear();
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, receiveData);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 20L);
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "Student-LEO-TLE-Updater/1.0");
    // HTTPS peer/host verification remains enabled (libcurl default).
    const CURLcode status = curl_easy_perform(curl);
    long httpStatus = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &httpStatus);
    if (status != CURLE_OK)
        std::cerr << "Network error: " << curl_easy_strerror(status) << "\n";
    else if (httpStatus != 200)
        std::cerr << "HTTP error: " << httpStatus << "\n";
    curl_easy_cleanup(curl);
    return status == CURLE_OK && httpStatus == 200 && !response.empty();
}

bool readTextFile(const std::string& filename, std::string& text) {
    std::ifstream in(filename);
    if (!in) return false;
    std::ostringstream buffer;
    buffer << in.rdbuf();
    if (in.bad()) return false;
    text = buffer.str();
    return true;
}

void removeCarriageReturn(std::string& line) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
}

bool validChecksum(const std::string& line) {
    if (line.size() != 69 || line[68] < '0' || line[68] > '9') return false;
    int sum = 0;
    for (size_t i = 0; i < 68; ++i) {
        if (line[i] >= '0' && line[i] <= '9') sum += line[i] - '0';
        else if (line[i] == '-') sum += 1;
    }
    return (sum % 10) == line[68] - '0';
}

bool digitsOnly(const std::string& s) {
    for (char ch : s) if (ch < '0' || ch > '9') return false;
    return !s.empty();
}

bool parseTle(const std::string& text, int expectedId, Tle& result) {
    std::istringstream input(text);
    std::string l1, l2, extra;
    if (!std::getline(input, l1) || !std::getline(input, l2)) return false;
    removeCarriageReturn(l1);
    removeCarriageReturn(l2);
    // The API is requested in 2LE format, without a satellite name line.
    while (std::getline(input, extra)) {
        removeCarriageReturn(extra);
        if (!extra.empty()) return false;
    }
    if (l1.size() != 69 || l2.size() != 69 ||
        l1[0] != '1' || l2[0] != '2' ||
        l1[1] != ' ' || l2[1] != ' ' ||
        l1.substr(2, 5) != l2.substr(2, 5) ||
        !validChecksum(l1) || !validChecksum(l2)) return false;

    // Traditional numeric NORAD IDs only; 6-digit/Alpha-5 IDs need OMM support.
    const std::string idField = l1.substr(2, 5);
    if (!digitsOnly(idField) || std::stoi(idField) != expectedId) return false;

    // Epoch is YYDDD.DDDDDDDD in columns 19-32 (zero-based: 18-31).
    const std::string yearField = l1.substr(18, 2);
    const std::string dayField = l1.substr(20, 12);
    if (!digitsOnly(yearField) || dayField.size() != 12 ||
        dayField[3] != '.' ||
        !digitsOnly(dayField.substr(0, 3)) ||
        !digitsOnly(dayField.substr(4))) return false;

    const int yy = std::stoi(yearField);
    const int year = yy < 57 ? 2000 + yy : 1900 + yy;
    const double day = std::stod(dayField);
    const bool leap = (year % 4 == 0) && ((year % 100 != 0) || year % 400 == 0);
    const int lastDay = leap ? 366 : 365;
    if (!std::isfinite(day) || day < 1.0 || day >= lastDay + 1.0) return false;

    result = {l1, l2, year * 1000.0 + day};
    return true;
}

bool saveTle(const Tle& tle) {
    const std::string tempName = std::string(kTleFile) + ".tmp";
    {
        std::ofstream out(tempName, std::ios::trunc);
        if (!out) return false;
        out << tle.line1 << '\n' << tle.line2 << '\n';
        out.flush();
        if (!out) {
            out.close();
            std::remove(tempName.c_str());
            return false;
        }
        out.close();
        if (!out) {
            std::remove(tempName.c_str());
            return false;
        }
    }
    // Atomic file replacement on the same filesystem, on macOS/POSIX.
    if (std::rename(tempName.c_str(), kTleFile) != 0) {
        std::perror("Failed to replace tle.txt");
        std::remove(tempName.c_str());
        return false;
    }
    return true;
}

bool checkForUpdate() {
    std::cout << "\nChecking CelesTrak for satellite " << kNoradId << "...\n";
    std::string oldText;
    Tle oldTle;
    const bool haveValidLocal =
        readTextFile(kTleFile, oldText) && parseTle(oldText, kNoradId, oldTle);
    if (haveValidLocal)
        std::cout << "Local epoch: " << std::fixed << std::setprecision(8)
                  << oldTle.epochKey << '\n';
    else
        std::cout << "No valid local TLE found.\n";

    std::string newText;
    Tle newTle;
    if (!downloadTle(kNoradId, newText) ||
        !parseTle(newText, kNoradId, newTle)) {
        std::cerr << "No usable download; existing tle.txt was not changed.\n";
        return haveValidLocal;
    }
    std::cout << "Online epoch: " << std::fixed << std::setprecision(8)
              << newTle.epochKey << '\n';
    if (haveValidLocal && newTle.epochKey <= oldTle.epochKey) {
        std::cout << "No newer TLE; keeping tle.txt.\n";
        return true;
    }
    if (!saveTle(newTle)) {
        std::cerr << "Could not save the new TLE.\n";
        return haveValidLocal;
    }
    std::cout << "Updated tle.txt successfully.\n";
    return true;
}
} // namespace

int main(int argc, char* argv[]) {
    const bool watch = argc == 2 && std::string(argv[1]) == "--watch";
    if (argc > 2 || (argc == 2 && !watch)) {
        std::cerr << "Usage: ./tle_updater [--watch]\n";
        return 1;
    }
    if (curl_global_init(CURL_GLOBAL_DEFAULT) != CURLE_OK) {
        std::cerr << "Failed to initialize libcurl.\n";
        return 1;
    }
    bool ok = false;
    do {
        ok = checkForUpdate();
        if (!watch) break;
        std::cout << "Next check in " << kUpdateHours << " hours.\n";
        std::this_thread::sleep_for(std::chrono::hours(kUpdateHours));
    } while (watch);
    curl_global_cleanup();
    return ok ? 0 : 1;
}
