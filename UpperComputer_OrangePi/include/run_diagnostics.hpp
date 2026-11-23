#pragma once
#include "json.hpp"
#include <functional>
#include <fstream>
#include <iostream>
#include <sstream>
namespace icar_runtime {
struct RunDiagnostics {
    std::string reportPath, tracePath, detectionsPath;
    std::ostringstream traceRows, detectionsRows;
    nlohmann::json summary={{"failure",""},{"frames",0},{"stop_confirmed",false}};
    void failure(const std::string &message) {
        const auto previous=summary.value("failure",std::string{});
        summary["failure"]=previous.empty()?message:previous+"; "+message;
    }
    // Each artifact is independent. Even a full trace disk must not discard the
    // recording or failure report; stop always precedes these filesystem writes.
    int finalize(const std::function<void()> &stop,
                 const std::function<nlohmann::json()> &saveRecording={}, int status=0) {
        summary["diagnostic_errors"]=nlohmann::json::array();
        auto attempt=[&](const char *artifact,const std::function<void()> &action) {
            try { action(); }
            catch(const std::exception &error) {
                summary["diagnostic_errors"].push_back({{"artifact",artifact},{"error",error.what()}});
                std::cerr << "[Diagnostic error] " << artifact << ": " << error.what() << '\n';
            }
            catch(...) {
                summary["diagnostic_errors"].push_back({{"artifact",artifact},{"error","unknown exception"}});
            }
        };
        attempt("stop",stop);
        const auto write=[](const std::string &path,const std::string &contents) {
            std::ofstream file(path);
            if(!file)throw std::runtime_error("Cannot open "+path);
            file << contents; file.flush();
            if(!file)throw std::runtime_error("Cannot write "+path);
        };
        summary["trace_file"]=tracePath; summary["detections_trace_file"]=detectionsPath;
        if(!tracePath.empty())attempt("trace",[&]{write(tracePath,traceRows.str());});
        if(!detectionsPath.empty())attempt("detections_trace",[&]{write(detectionsPath,detectionsRows.str());});
        if(saveRecording)attempt("camera_recording",[&]{summary["camera_recording"]=saveRecording();});
        if(!reportPath.empty())attempt("report",[&]{write(reportPath,summary.dump(2)+"\n");});
        std::cout << "[Summary] " << summary.dump() << '\n';
        return !summary.value("failure",std::string{}).empty() || !summary["diagnostic_errors"].empty()?1:status;
    }
};
}
