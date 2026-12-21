#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>

#include <spectacularAI/vio.hpp>
#include <spectacularAI/replay.hpp>

std::string readFileToString(const std::string &filename) {
    std::ifstream f(filename);
    std::ostringstream oss;
    oss << f.rdbuf();
    return oss.str();
}

bool fileExists(const std::string &filePath) {
    std::ifstream dataFile(filePath);
    return dataFile.is_open();
}

const char* statusValueToString(spectacularAI::StatusValue value) {
    switch (value) {
        case spectacularAI::StatusValue::NO: return "NO";
        case spectacularAI::StatusValue::YES: return "YES";
        case spectacularAI::StatusValue::NOT_AVAILABLE: return "NOT_AVAILABLE";
        case spectacularAI::StatusValue::DEPRECATED: return "DEPRECATED";
    }
    return "";
}

std::string statusToJson(const spectacularAI::VioOutput &vioOutput) {
    const spectacularAI::StatusValue *values = vioOutput.getStatusData();
    const char * const *names = spectacularAI::VioOutput::getStatusNames();
    const std::size_t n = spectacularAI::VioOutput::getStatusSize();

    std::ostringstream oss;
    oss.precision(17);
    oss << "{\"time\":" << vioOutput.pose.time << ",\"status\":{";
    for (std::size_t i = 0; i < n; ++i) {
        if (i > 0) oss << ",";
        oss << "\"" << names[i] << "\":\"" << statusValueToString(values[i]) << "\"";
    }
    oss << "}}";
    return oss.str();
}

int main(int argc, char *argv[]) {
    std::vector<std::string> arguments(argv, argv + argc);
    std::unique_ptr<std::ofstream> outputFile;
    std::string inputFolder;
    std::string userConfigurationYaml;
    bool realtime = false;
    bool print = false;
    bool flags = false;
    for (size_t i = 1; i < arguments.size(); ++i) {
        const std::string &argument = arguments.at(i);
        if (argument == "-o") {
            outputFile = std::make_unique<std::ofstream>(arguments.at(++i));
            assert(outputFile->is_open());
        }
        else if (argument == "-i") inputFolder = arguments.at(++i);
        else if (argument == "-c") userConfigurationYaml = readFileToString(arguments.at(++i));
        else if (argument == "--realtime") realtime = true;
        else if (argument == "--print") print = true;
        else if (argument == "--flags") flags = true;
    }
    if (inputFolder.empty()) {
        std::cout << "Please specify input directory using `-i`."<< std::endl;
        return 0;
    }

    // The Replay API builder takes as input the main API builder as a way to share
    // configuration methods.
    spectacularAI::Vio::Builder vioBuilder = spectacularAI::Vio::builder()
        .setConfigurationYAML(userConfigurationYaml);

    std::unique_ptr<spectacularAI::Replay> replay
        = spectacularAI::Replay::builder(inputFolder, vioBuilder).build();
    replay->setPlaybackSpeed(realtime ? 1.0 : -1.0);

    double prevStatusTime = -1.0;
    replay->setOutputCallback([&](spectacularAI::VioOutputPtr vioOutput) {
        if (outputFile) *outputFile << vioOutput->asJson().c_str() << std::endl;
        if (print) std::cout << vioOutput->asJson().c_str() << std::endl;
        if (flags && (outputFile || print) && (prevStatusTime < 0.0 || vioOutput->pose.time >= prevStatusTime + 1.0)) {
            prevStatusTime = vioOutput->pose.time;
            const std::string statusJson = statusToJson(*vioOutput);
            if (outputFile) *outputFile << statusJson << std::endl;
            if (print) std::cout << statusJson << std::endl;
        }
    });

    const auto t0 = std::chrono::steady_clock::now();

    replay->runReplay();

    const auto time = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    printf("Replay took %.2fs\n", 1e-3 * time);

    return 0;
}
