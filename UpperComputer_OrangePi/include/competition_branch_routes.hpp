#pragma once
#include "competition_controller.hpp"
#include "vehicle_footprint.hpp"
#include "../track/standard/standard.h"
#include <limits>
#include <queue>

namespace competition {
struct EntryPath {
    EntryPathObservation observation;
    std::vector<cv::Point> center;
    cv::Point lookahead{-1,-1}, origin{-1,-1};
    float angleDeg = 0;
};
struct BranchRoutes {
    EntryPath turn, straight;
    cv::Mat road, turnRoad, straightRoad;
    std::vector<cv::Point> straightDivider, turnDivider;
    cv::Point islandTip{-1,-1}, turnExit{-1,-1}, straightExit{-1,-1};
    bool splitDetected = false, lowerBoundaryVisible = false;
};

namespace branch_detail {
inline cv::Mat roadMask(const cv::Mat &image, bool dark, const VisionSettings &v = {}) {
    if (image.size()!=cv::Size(320,240) || image.type()!=CV_8UC3) return {};
    cv::Mat gray,mask,labels,stats,centroids;
    cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);
    double low,high; cv::minMaxLoc(gray(cv::Rect(0,30,320,210)),&low,&high);
    if(high-low<v.branchContrastMin) return {};
    cv::threshold(gray,mask,0,255,(dark?cv::THRESH_BINARY_INV:cv::THRESH_BINARY)|cv::THRESH_OTSU);
    cv::Mat paint; cv::bitwise_not(mask,paint);
    const int n=cv::connectedComponentsWithStats(paint,labels,stats,centroids);
    std::vector<unsigned char> fill(n,0);
    for(int i=1;i<n;++i) {
        const int x=stats.at<int>(i,cv::CC_STAT_LEFT),y=stats.at<int>(i,cv::CC_STAT_TOP);
        const int w=stats.at<int>(i,cv::CC_STAT_WIDTH);
        const int h=stats.at<int>(i,cv::CC_STAT_HEIGHT),area=stats.at<int>(i,cv::CC_STAT_AREA);
        const bool enclosed=x>0 && y>0 && x+w<320 && w<=80 && area<=3072;
        const bool borderSpeck=(x==0 || x+w==320) && y>40 && y+h<220 && w<=40 && h<=6 && area<=120;
        fill[i]=enclosed || borderSpeck;
    }
    for(int y=25;y<240;++y) for(int x=0;x<320;++x)
        if(fill[labels.at<int>(y,x)]) mask.at<unsigned char>(y,x)=255;
    mask.rowRange(0,25).setTo(0);
    int seed=-1;
    for(int d=0;d<=60 && seed<0;++d) for(int x:{160-d,160+d})
        if(x>=0 && x<320 && mask.at<unsigned char>(220,x)) { seed=x; break; }
    if(seed<0) return {};
    cv::floodFill(mask,{seed,220},127,0,0,4);
    return mask==127;
}
struct Port { int top=-1,bottom=-1; bool clipped=false; };
inline Port sidePort(const cv::Mat &road,const cv::Mat &labels,const cv::Mat &stats,const VisionSettings &v = {}) {
    Port best;
    int bestIslandWidth=-1;
    std::array<unsigned char,240> border{};
    for(int y=30;y<240;++y) border[y]=road.at<unsigned char>(y,1);
    // A thin stripe touching the frame must not split one outlet into two.
    for(int y=31;y<239;) {
        if(border[y]) {++y;continue;}
        const int a=y; while(y<240 && !border[y])++y;
        if(a>30 && y<240 && y-a<=4 && border[a-1])
            for(int k=a;k<y;++k)border[k]=255;
    }
    // A lateral exit is on the SIDE of the image, not necessarily a far row.
    for(int y=30;y<240;) {
        if(!border[y]) { ++y; continue; }
        const int a=y;
        while(y<240 && border[y]) ++y;
        if(y-a>=v.branchPortMinHeight && a<v.branchPortMaxTop) {
            const int label=labels.at<int>(a-1,1);
            const int top=stats.at<int>(label,cv::CC_STAT_TOP),height=stats.at<int>(label,cv::CC_STAT_HEIGHT);
            const int width=stats.at<int>(label,cv::CC_STAT_WIDTH);
            // Preserve the legacy port-ranking heuristic; configurable island
            // minima below are detection gates, not outlet preference weights.
            const bool island=label>0 && top>25 && top+height<240 && width<280 &&
                width>=20 && height>=12 && stats.at<int>(label,cv::CC_STAT_AREA)>=250;
            const int score=island?width:0;
            if(score>=bestIslandWidth) {best={a,y-1,y==240};bestIslandWidth=score;}
        }
    }
    return best;
}
inline cv::Point componentTip(const cv::Mat &labels,int label,int minY=25) {
    if(label<=0) return {-1,-1};
    int far=-1,sy=0,count=0;
    for(int y=minY;y<labels.rows;++y) for(int x=0;x<labels.cols;++x) {
        if(labels.at<int>(y,x)!=label) continue;
        if(x>far) { far=x; sy=y; count=1; }
        else if(x==far) { sy+=y; ++count; }
    }
    return count?cv::Point(far,sy/count):cv::Point(-1,-1);
}
inline bool safeSegment(const cv::Mat &mask,cv::Point a,cv::Point b) {
    if(!cv::Rect(0,0,320,240).contains(a) || !cv::Rect(0,0,320,240).contains(b)) return false;
    cv::LineIterator pixels(mask,a,b,8);
    for(int i=0;i<pixels.count;++i,++pixels) if(!**pixels) return false;
    return true;
}
// Each route has its own corridor and destination. Clearance is measured
// against that corridor, including its explicit virtual closing boundary.
inline cv::Point pathStart(const cv::Mat &safe) {
    if(safe.empty()) return {-1,-1};
    if(safe.at<unsigned char>(220,160)) return {160,220};
    int chosen=-1,best=1000;
    for(int x=100;x<=220;) {
        if(!safe.at<unsigned char>(220,x)) {++x;continue;}
        const int a=x;
        while(x<=220 && safe.at<unsigned char>(220,x))++x;
        const int center=(a+x-1)/2;
        if(x-a>=16 && std::abs(center-160)<best) {chosen=center;best=std::abs(center-160);}
    }
    return {chosen,220};
}
inline std::vector<cv::Point> corridorPath(const cv::Mat &mask,cv::Point goal) {
    if(mask.empty() || !cv::Rect(0,0,320,240).contains(goal) || !mask.at<unsigned char>(goal)) return {};
    cv::Mat clearance; cv::distanceTransform(mask,clearance,cv::DIST_L2,3);
    cv::Mat safe=(clearance>=3.f);
    if(!safe.at<unsigned char>(goal)) return {};
    const cv::Point start=pathStart(safe);
    if(start.x<0) return {};
    // Preserve the incoming heading rather than starting on an opening edge.
    cv::Point launch=start;
    for(int i=0;i<12 && launch.y>goal.y+6;++i) {
        if(!safe.at<unsigned char>(launch.y-1,launch.x)) break;
        --launch.y;
    }
    constexpr int size=320*240;
    std::vector<float> cost(size,std::numeric_limits<float>::infinity());
    std::vector<int> parent(size,-1);
    using Item=std::pair<float,int>;
    std::priority_queue<Item,std::vector<Item>,std::greater<Item>> queue;
    cv::Point approach=goal;
    if(goal.x==1 && safeSegment(safe,goal+cv::Point(16,0),goal)) approach.x+=16;
    const int first=launch.y*320+launch.x,last=approach.y*320+approach.x;
    auto heuristic=[&](int x,int y){return float(std::hypot(x-approach.x,y-approach.y));};
    cost[first]=0; queue.push({heuristic(launch.x,launch.y),first});
    const int dx[]{-1,0,1,-1,1,-1,0,1},dy[]{-1,-1,-1,0,0,1,1,1};
    while(!queue.empty()) {
        const auto [priority,id]=queue.top(); queue.pop();
        const int x=id%320,y=id/320;
        if(priority>cost[id]+heuristic(x,y)+.001f) continue;
        if(id==last) break;
        for(int d=0;d<8;++d) {
            const int nx=x+dx[d],ny=y+dy[d];
            if(nx<0 || nx>=320 || ny<25 || ny>220 || !safe.at<unsigned char>(ny,nx)) continue;
            if(dx[d] && dy[d] && (!safe.at<unsigned char>(y,nx) || !safe.at<unsigned char>(ny,x))) continue;
            const float distance=clearance.at<float>(ny,nx);
            const float step=(dx[d] && dy[d]?1.414214f:1.f)*(1+196/(distance*distance));
            const int next=ny*320+nx;
            if(cost[id]+step<cost[next]) {
                cost[next]=cost[id]+step; parent[next]=id;
                queue.push({cost[next]+heuristic(nx,ny),next});
            }
        }
    }
    if(!std::isfinite(cost[last])) return {};
    std::vector<cv::Point> points;
    for(int id=last;id>=0;id=parent[id]) { points.emplace_back(id%320,id/320); if(id==first)break; }
    std::reverse(points.begin(),points.end());
    if(approach!=goal) for(int x=approach.x-1;x>=goal.x;--x)points.emplace_back(x,goal.y);
    for(int y=launch.y+1;y<=start.y;++y) points.insert(points.begin(),{start.x,y});
    const auto dense=points;
    for(size_t i=1;i<dense.size();++i) if(!safeSegment(safe,dense[i-1],dense[i])) return {};
    // Every smoothed segment must remain inside this branch's safe corridor.
    for(int pass=0;pass<6;++pass) {
        auto smoothed=points;
        for(size_t i=4;i+12<points.size();++i) {
            cv::Point sum; int count=0;
            for(int k=std::max(0,int(i)-16);k<=std::min(int(points.size())-1,int(i)+16);++k) { sum+=points[k]; ++count; }
            const cv::Point p((sum.x+count/2)/count,(sum.y+count/2)/count);
            if(safeSegment(safe,smoothed[i-1],p) && safeSegment(safe,p,points[i+1])) smoothed[i]=p;
        }
        points=std::move(smoothed);
    }
    std::vector<cv::Point> sampled;
    for(const auto &p:points) if(sampled.empty() || cv::norm(p-sampled.back())>=3) sampled.push_back(p);
    if(sampled.empty() || sampled.back()!=goal) sampled.push_back(goal);
    // Rounding a smoothed or sampled bend can cut across a border even though
    // A* found a safe route. Keep its verified dense route in that case.
    for(size_t i=1;i<sampled.size();++i)
        if(!safeSegment(safe,sampled[i-1],sampled[i])) return dense;
    return sampled;
}
inline cv::Point forwardGoal(const cv::Mat &mask,int minimumX=0,int maximumY=100) {
    if(mask.empty())return {-1,-1};
    cv::Mat clearance; cv::distanceTransform(mask,clearance,cv::DIST_L2,3);
    cv::Mat reachable=clearance>=3.f;
    const auto start=pathStart(reachable);
    if(start.x<0)return {-1,-1};
    cv::floodFill(reachable,start,127,0,0,4);
    for(int y=30;y<=std::min(maximumY,200);++y) {
        int longest=0,chosen=-1;
        for(int x=std::max(0,minimumX);x<320;) {
            if(reachable.at<unsigned char>(y,x)!=127 || clearance.at<float>(y,x)<4) { ++x; continue; }
            const int a=x;
            while(x<320 && reachable.at<unsigned char>(y,x)==127 && clearance.at<float>(y,x)>=4) ++x;
            if(x-a>longest && x-a>=8) { longest=x-a; chosen=(a+x-1)/2; }
        }
        if(chosen>=0) return {chosen,y};
    }
    return {-1,-1};
}
inline cv::Mat startComponent(const cv::Mat &mask) {
    if(mask.empty() || !mask.at<unsigned char>(220,160)) return mask;
    auto connected=mask.clone(); cv::floodFill(connected,{160,220},127,0,0,4);
    return connected==127;
}
inline EntryPath steering(std::vector<cv::Point> points,Standard &track) {
    EntryPath path; path.center=std::move(points);
    if(path.center.size()<8) return path;
    const auto reference=track.vehicleReference();
    const double lookahead=track.entryLookaheadPixels();
    double best=std::numeric_limits<double>::infinity();
    int targetX=0,targetY=0;
    for(const auto &point:path.center) {
        int x,y;
        if(!track.general.transf(x,y,point.x,point.y) || y>=reference.y-10) continue;
        const double error=std::abs(std::hypot(x-reference.x,reference.y-y)-lookahead);
        if(error<best) { best=error; targetX=x; targetY=y; path.lookahead=point; }
    }
    if(best>lookahead*.6) return path;
    path.angleDeg=float(std::atan2(targetX-reference.x,reference.y-targetY+track.entryWheelbasePixels())*180/CV_PI);
    path.observation.servo=std::clamp(int(std::lround(3840-30*track._config.steering_p*path.angleDeg)),3000,4700);
    path.observation.valid=true;
    int x,y;
    if(track.general.Reverse_transf(x,y,int(reference.x),int(reference.y))) path.origin={x,y};
    path.observation.aligned=track.trackState==Standard::TRACK_BOTH &&
        track.pointsEdgeLeft_size>=60 && track.pointsEdgeRight_size>=60 &&
        std::abs(track.aim_angle)<=8 && std::abs(path.angleDeg)<=8;
    return path;
}
} // namespace branch_detail

inline BranchRoutes planBranchRoutes(const cv::Mat &image,Standard &track,int side) {
    BranchRoutes routes;
    if(side!=1 && side!=-1) return routes;
    cv::Mat road=branch_detail::roadMask(image,track._config.track_dark_surface,track._config.competitionVision);
    if(road.empty()) return routes;
    if(side<0) cv::flip(road,road,1);
    routes.road=road.clone(); routes.turnRoad=road.clone(); routes.straightRoad=road.clone();
    cv::Mat outside,labels,stats,centroids;
    cv::bitwise_not(road,outside);
    cv::connectedComponentsWithStats(outside,labels,stats,centroids);
    const auto port=branch_detail::sidePort(road,labels,stats,track._config.competitionVision);
    if(port.top>=0) {
        const int label=labels.at<int>(port.top-1,1);
        const auto &v=track._config.competitionVision;
        if(label>0 && stats.at<int>(label,cv::CC_STAT_TOP)>25 &&
           stats.at<int>(label,cv::CC_STAT_WIDTH)<280 && stats.at<int>(label,cv::CC_STAT_WIDTH)>=v.branchIslandMinWidth &&
           stats.at<int>(label,cv::CC_STAT_HEIGHT)>=v.branchIslandMinHeight &&
           stats.at<int>(label,cv::CC_STAT_AREA)>=v.branchIslandMinArea)
            routes.islandTip=branch_detail::componentTip(labels,label);
        const int end=port.clipped?std::min(port.bottom,port.top+50):port.bottom;
        routes.turnExit={1,(port.top+end)/2};
        if(routes.islandTip.x>=15 && routes.islandTip.y<200) {
            routes.splitDetected=true;
            cv::Point near(0,239);
            if(!port.clipped && port.bottom+1<240) {
                near=branch_detail::componentTip(labels,labels.at<int>(port.bottom+1,0),port.bottom+1);
                routes.lowerBoundaryVisible=near.x>=0;
            }
            if(near.x<0 || near.y<=routes.islandTip.y+15) near={0,239};
            const auto tip=routes.islandTip;
            const double height=near.y-tip.y;
            // Straight: close the lateral mouth with the user's divider.
            for(int y=near.y;y>=tip.y;--y) {
                const double t=double(near.y-y)/height,blend=t*t*(3-2*t);
                const int x=int(std::lround(near.x+(tip.x-near.x)*blend));
                routes.straightDivider.emplace_back(x,y);
                if(x>0) routes.straightRoad.row(y).colRange(0,x).setTo(0);
            }
            // Turn: close the forward mouth. The island underside and explicit
            // virtual cap now bound a different corridor, ending on the left.
            int right=tip.x;
            while(right+1<320 && road.at<unsigned char>(tip.y,right+1)) ++right;
            routes.turnDivider={{tip.x,tip.y},{right,tip.y}};
            routes.turnRoad.rowRange(0,tip.y+1).setTo(0);
        }
    }
    routes.straightRoad=branch_detail::startComponent(routes.straightRoad);
    routes.turnRoad=branch_detail::startComponent(routes.turnRoad);
    routes.straightExit=branch_detail::forwardGoal(routes.straightRoad,routes.splitDetected?routes.islandTip.x+3:0);
    auto straight=branch_detail::corridorPath(routes.straightRoad,routes.straightExit);
    std::vector<cv::Point> turn;
    if(routes.turnExit.x>=0) turn=branch_detail::corridorPath(routes.turnRoad,routes.turnExit);
    else turn=straight; // A single acquired corridor has no competing branch.
    if(side<0) {
        auto mirror=[](cv::Point &p){if(p.x>=0)p.x=319-p.x;};
        for(auto *points:{&turn,&straight,&routes.straightDivider,&routes.turnDivider}) for(auto &p:*points) mirror(p);
        for(auto *p:{&routes.islandTip,&routes.turnExit,&routes.straightExit}) mirror(*p);
        cv::flip(routes.road,routes.road,1); cv::flip(routes.turnRoad,routes.turnRoad,1); cv::flip(routes.straightRoad,routes.straightRoad,1);
    }
    if(!vehicleFitsImagePath(routes.turnRoad,turn,track._config))turn.clear();
    if(!vehicleFitsImagePath(routes.straightRoad,straight,track._config))straight.clear();
    routes.turn=branch_detail::steering(std::move(turn),track);
    routes.turn.observation.singleCorridor=routes.turnExit.x<0;
    routes.turn.observation.branchVisible=routes.splitDetected && routes.turn.observation.valid;
    routes.turn.observation.branchExitY=routes.turnExit.y;
    routes.straight=branch_detail::steering(std::move(straight),track);
    return routes;
}
inline EntryPath planParkingEntry(const cv::Mat &image,Standard &track,int side) {
    return planBranchRoutes(image,track,side).turn;
}
inline void observeBranchRoutes(const BranchRoutes &routes,int side,Observation &o) {
    o.entryPath=routes.turn.observation;
    o.branchPath=routes.turn.observation; o.branchPathSide=side;
    o.straightPath=routes.straight.observation; o.junctionVisible=routes.splitDetected;
    // Route evidence is independently connected to the vehicle. A failed
    // ordinary left/right boundary pair cannot veto both valid alternatives.
    o.roadVisible=o.roadVisible || routes.turn.observation.valid || routes.straight.observation.valid;
}
inline BranchRoutes planTaskBranchRoutes(const cv::Mat &image,Standard &track,const Settings &settings,
                                        const Controller &controller,Observation &o) {
    const int side=controller.requestedRouteSide(o);
    auto routes=planBranchRoutes(image,track,side);
    observeBranchRoutes(routes,side,o);
    if(side!=settings.entrySide) {
        // Parking and construction can request opposite sides. Evaluate the
        // parking geometry independently before resolving command priority.
        auto parking=planBranchRoutes(image,track,settings.entrySide);
        o.entryPath=parking.turn.observation;
        if(controller.requestedRouteSide(o)==settings.entrySide) {
            routes=std::move(parking); observeBranchRoutes(routes,settings.entrySide,o);
        }
    }
    // After turning, the old island can leave the view and a different near
    // border can resemble a new fork. Do not cap that border across the lane.
    // A replacement must be a CURRENT, clearance-checked forward path, with
    // three consecutive frames still steering into the requested branch.
    if(controller.branchTurnCommitted() && !routes.road.empty()) {
        const auto goal=branch_detail::forwardGoal(routes.road);
        auto acquired=branch_detail::steering(branch_detail::corridorPath(routes.road,goal),track);
        if(!vehicleFitsImagePath(routes.road,acquired.center,track._config))acquired.observation.valid=false;
        const bool candidate=acquired.observation.valid &&
            (controller.followingEntryCorridor() ||
             ((!routes.splitDetected || routes.islandTip.y>=120) &&
              side*(acquired.observation.servo-3840)>=150));
        const bool choose=candidate && (controller.followingEntryCorridor() ||
            controller.entryCorridorConfirmationFrames()+1>=3);
        if(choose) {
            acquired.observation.acquiredCorridor=true;
            acquired.observation.singleCorridor=true;
            routes.turn=std::move(acquired); routes.turnRoad=routes.road.clone();
            routes.turnDivider.clear(); routes.turnExit=goal;
            observeBranchRoutes(routes,side,o);
        }
        routes.turn.observation.corridorCandidate=candidate;
        o.branchPath.corridorCandidate=candidate;
        if(side==settings.entrySide)o.entryPath.corridorCandidate=candidate;
    }
    return routes;
}
} // namespace competition





