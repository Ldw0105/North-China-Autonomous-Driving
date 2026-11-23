// Offline only: original frame timestamps and detections; never opens serial.
#include "../include/competition_entry_path.hpp"
#include "../include/competition_vision.hpp"
#include "../include/serial_config.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
int main(int argc, char **argv) {
    try {
        if (argc != 4) throw std::runtime_error("CONFIG RECORDING_DIRECTORY OUTPUT_PREFIX");
        std::ifstream configInput(argv[1]); nlohmann::json configJson; configInput >> configJson;
        Config config = configJson.get<Config>();
        config.enAI = config.debug = config.saveImg = config.en_show = config.track_prefer_right = false;
        config.serial.motion_enabled = true;
        Standard track(config);
        const auto settings = competition::Settings::read(configJson.at("competition"));
        competition::Controller controller(settings);
        const auto directory = std::filesystem::path(argv[2]);
        std::ifstream index(directory / "index.jsonl");
        if (!index) throw std::runtime_error("Recording index not found");
        std::ofstream csv(std::string(argv[3]) + ".csv");
        const auto framesDirectory = std::filesystem::path(std::string(argv[3])+"-frames");
        std::filesystem::create_directories(framesDirectory);
        const auto masksDirectory = std::filesystem::path(std::string(argv[3])+"-masks");
        std::filesystem::create_directories(masksDirectory);
        auto pointJson = [](const auto &values) {
            auto points = nlohmann::json::array();
            for (const auto &p : values) points.push_back({p.x,p.y});
            return points;
        };
        csv << "frame,time_s,state,valid,raw_servo,path_valid,path_angle_deg,path_servo,path_aligned,alignment_frames,proposed_servo,pwm,error\n";
        nlohmann::json rows = nlohmann::json::array();
        std::vector<PredictResult> empty;
        std::string line;
        double maxProcessingMs = 0;
        for (; std::getline(index,line);) {
            const auto started = std::chrono::steady_clock::now();
            const auto saved = nlohmann::json::parse(line);
            cv::Mat image = cv::imread((directory / saved.at("raw_file").get<std::string>()).string());
            if (image.empty()) throw std::runtime_error("Missing raw image");
            const auto original = image.clone();
            cv::resize(image,image,{320,240});
            auto result = track.run(image.clone(),empty,0);
            competition::Observation o;
            o.nowMs = int64_t(std::llround(saved.at("time_s").get<double>() * 1000));
            o.detectionSequence = saved.at("detection_sequence");
            o.detectionAgeMs = saved.at("detection_age_ms");
            o.trackValid = result.track_valid && !track.Stop_flag;
            o.trackServo = result.pwm; o.trackSpeed = o.trackValid ? result.speed : config.speedLow;
            for (const auto &object : saved.at("objects")) {
                const std::string label = object.at("label");
                const auto found = std::find(competition::classNames.begin(),competition::classNames.end(),label);
                if (found == competition::classNames.end()) continue;
                o.detections.push_back({int(found-competition::classNames.begin()),label,object.at("score"),
                    object.at("x"),object.at("y"),object.at("width"),object.at("height")});
            }
            competition::observeGeometry(image,track,settings,o);
            const auto routes = competition::planTaskBranchRoutes(image,track,settings,controller,o);
            const int routeSide=o.branchPathSide;
            const auto &path = routes.turn;
            const auto decision = controller.update(o);
            float previewAngle=0; cv::Point previewTarget{-1,-1};
            const bool previewValid=track.previewSteering(settings.curvePreviewMetres,previewAngle,previewTarget);
            const auto command = mapControl(decision.speed,decision.servo,config.serial);
            std::vector<cv::Point> ordinaryCenter;
            for (const auto &p : track.t_CenterEdge) {
                int x,y;
                if (track.general.Reverse_transf(x,y,p.x,p.y)) ordinaryCenter.emplace_back(x,y);
            }
            char frameName[32];
            std::snprintf(frameName,sizeof(frameName),"frame_%06d.png",saved.at("frame").get<int>());
            maxProcessingMs = std::max(maxProcessingMs,std::chrono::duration<double,std::milli>(
                std::chrono::steady_clock::now()-started).count());
            nlohmann::json row = {{"frame",saved.at("frame")},{"time_s",saved.at("time_s")},
                {"state",decision.state},{"valid",decision.valid},{"raw_servo",result.pwm},
                {"near_angle",track.near_angle},{"far_angle",track.far_angle},{"aim_angle",track.aim_angle},
                {"near_target",{track.near_target.x,track.near_target.y}},{"far_target",{track.far_target.x,track.far_target.y}},
                {"preview_valid",previewValid},{"preview_angle",previewAngle},{"preview_target",{previewTarget.x,previewTarget.y}},
                {"curve_preview_applied",decision.state=="cruise" && !o.junctionVisible && o.curvePreviewValid},
                {"curve_lead_angle",o.curveLeadAngle},{"curve_boundary_conflict",o.curveBoundaryConflict},
                {"stop_pending",controller.stopPending()},
                {"entry_trigger",controller.entryTriggerName()},{"entry_geometry_frames",controller.entryGeometryFrames()},
                {"entry_corridor_candidate",path.observation.corridorCandidate},
                {"entry_acquired_corridor",path.observation.acquiredCorridor},
                {"raw_track_valid",o.trackValid},{"lane_left",o.laneLeft},{"lane_right",o.laneRight},
                {"bay_visible",o.bayVisible},{"exit_visible",o.exitVisible},
                {"path_valid",path.observation.valid},{"path_angle_deg",path.angleDeg},
                {"path_servo",path.observation.servo},{"path_aligned",path.observation.aligned},
                {"alignment_frames",controller.entryAlignmentFrames()},
                {"proposed_servo",command.servo},{"pwm",command.speed},{"error",decision.error},
                {"left_boundary",pointJson(track.pointsEdgeLeft)},{"right_boundary",pointJson(track.pointsEdgeRight)},
                {"ordinary_center",pointJson(ordinaryCenter)},{"entry_center",pointJson(path.center)},
                {"lookahead",{path.lookahead.x,path.lookahead.y}},{"origin",{path.origin.x,path.origin.y}},
                {"entry_control_active",controller.enteringParking() && decision.valid},
                {"split_detected",routes.splitDetected},{"lower_boundary_visible",routes.lowerBoundaryVisible},
                {"road_mask_available",!routes.road.empty()},
                {"route_side",routeSide},{"turn_single_corridor",path.observation.singleCorridor},
                {"straight_valid",routes.straight.observation.valid},{"straight_servo",routes.straight.observation.servo},
                {"straight_center",pointJson(routes.straight.center)},
                {"straight_lookahead",{routes.straight.lookahead.x,routes.straight.lookahead.y}},
                {"straight_divider",pointJson(routes.straightDivider)},{"turn_divider",pointJson(routes.turnDivider)},
                {"island_tip",{routes.islandTip.x,routes.islandTip.y}},
                {"turn_exit",{routes.turnExit.x,routes.turnExit.y}},{"straight_exit",{routes.straightExit.x,routes.straightExit.y}},
                {"overlay_file",frameName}};
            rows.push_back(row);
            csv << saved.at("frame") << ',' << saved.at("time_s") << ',' << decision.state << ','
                << decision.valid << ',' << result.pwm << ',' << path.observation.valid << ',' << path.angleDeg << ','
                << path.observation.servo << ',' << path.observation.aligned << ',' << controller.entryAlignmentFrames()
                << ',' << command.servo << ',' << command.speed << ',' << decision.error << '\n';
            auto drawn = original.clone();
            const double sx = double(drawn.cols)/320, sy = double(drawn.rows)/240;
            const bool showCandidates=routes.splitDetected || controller.enteringParking() || decision.state=="branch_turn";
            auto scaled = [&](const auto &values) {
                std::vector<cv::Point> points;
                for (const auto &p : values) points.emplace_back(int(std::lround(p.x*sx)),int(std::lround(p.y*sy)));
                return points;
            };
            if (showCandidates && routes.straightDivider.size()>1) cv::polylines(drawn,scaled(routes.straightDivider),false,{0,200,255},1);
            if (showCandidates && routes.turnDivider.size()>1) cv::polylines(drawn,scaled(routes.turnDivider),false,{0,200,255},1);
            if (decision.state=="cruise" && !o.junctionVisible && ordinaryCenter.size()>1) {
                cv::polylines(drawn,scaled(ordinaryCenter),false,{40,230,40},2);
                if(track.near_target.x>=0)cv::circle(drawn,scaled(std::vector<cv::Point>{track.near_target}).front(),5,{255,255,0},2);
                if(previewValid && previewTarget.x>=0)cv::circle(drawn,scaled(std::vector<cv::Point>{previewTarget}).front(),7,{0,140,255},2);
            }
            if (showCandidates && routes.straight.observation.valid && routes.straight.center.size()>1) cv::polylines(drawn,scaled(routes.straight.center),false,{255,200,30},3);
            if (showCandidates && path.observation.valid && path.center.size() > 1) cv::polylines(drawn,scaled(path.center),false,{255,0,255},3);
            if (showCandidates && path.observation.valid && path.lookahead.x >= 0) {
                const auto target = scaled(std::vector<cv::Point>{path.lookahead}).front();
                cv::circle(drawn,target,7,{0,255,255},2);
                if (path.origin.x >= 0)
                    cv::arrowedLine(drawn,scaled(std::vector<cv::Point>{path.origin}).front(),target,{0,255,255},1,cv::LINE_AA,0,.08);
            }
            cv::rectangle(drawn,{0,0,drawn.cols,48},{24,24,24},-1);
            cv::putText(drawn,"F"+std::to_string(saved.at("frame").get<int>())+"  "+decision.state+
                "  servo="+std::to_string(command.servo),{8,19},cv::FONT_HERSHEY_SIMPLEX,.48,{240,240,240},1,cv::LINE_AA);
            cv::putText(drawn,showCandidates?"MAGENTA: TURN   CYAN: CONTINUE   YELLOW: VIRTUAL DIVIDER":
                "GREEN: TRACK   CYAN CIRCLE: NEAR   ORANGE CIRCLE: PREVIEW",
                {8,40},cv::FONT_HERSHEY_SIMPLEX,.43,{220,190,255},1,cv::LINE_AA);
            if (!cv::imwrite((framesDirectory / frameName).string(),drawn)) throw std::runtime_error("Overlay save failed");
            for(const auto &item : std::vector<std::pair<std::string,cv::Mat>>{{"road",routes.road},{"turn",routes.turnRoad},{"straight",routes.straightRoad}}) {
                const cv::Mat mask=item.second.empty()?cv::Mat::zeros(240,320,CV_8UC1):item.second;
                const std::string base=std::filesystem::path(frameName).stem().string()+"-"+item.first;
                cv::imwrite((masksDirectory/(base+".png")).string(),mask);
                auto visual=cv::Mat(); cv::cvtColor(mask,visual,cv::COLOR_GRAY2BGR);
                if(item.first!="road") {
                    const auto &candidate=item.first=="turn"?path:routes.straight;
                    const auto &divider=item.first=="turn"?routes.turnDivider:routes.straightDivider;
                    if(divider.size()>1)cv::polylines(visual,divider,false,{0,200,255},1);
                    if(candidate.observation.valid && candidate.center.size()>1)cv::polylines(visual,candidate.center,false,item.first=="turn"?cv::Scalar(255,0,255):cv::Scalar(255,180,0),2);
                    if(candidate.observation.valid && candidate.lookahead.x>=0)cv::circle(visual,candidate.lookahead,3,{0,0,255},1);
                }
                cv::resize(visual,visual,original.size(),0,0,cv::INTER_NEAREST);
                cv::imwrite((masksDirectory/(base+"-path.png")).string(),visual);
            }
        }
        nlohmann::json report = {{"serial_enabled",false},{"frames",rows.size()},
            {"interpretation","Historical observations only; changed controls do not generate a new physical trajectory."},
            {"max_processing_ms_including_image_decode",maxProcessingMs},{"rows",rows}};
        report["frames_directory"] = framesDirectory.string();
        std::ofstream output(std::string(argv[3])+".json"); output << report.dump(2) << '\n';
        std::cout << "frames=" << rows.size() << " max_ms=" << maxProcessingMs << " serial_enabled=false\n";
    } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
