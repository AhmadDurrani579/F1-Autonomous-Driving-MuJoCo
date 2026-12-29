#include <SignPointEstimate.h>
#include <cstdio>
#include <limits>
using namespace f1::fusion;
static int failures=0;
void check(bool x,const char* s){std::printf("%s %s\n",x?"PASS":"FAIL",s);if(!x)++failures;}
Point3 fromImage(double u,double v,double depth) {
 const double ty=std::tan(60.0*3.14159265358979323846/360.0),tx=ty*1920.0/1080.0;
 return {(u-0.5)*2*depth*tx,depth,(0.5-v)*2*depth*ty};
}
int main(){
 CameraFrame camera{};camera.generation=1;camera.sequence=22;camera.timestamp=2.11;
 camera.cameraToWorld={1,0,0,0,0,-1,0,1,0};camera.verticalFovDeg=60;camera.width=1920;camera.height=1080;
 DetectionFrame frame{};frame.generation=1;frame.sequence=22;frame.timestamp=2.11;
 Detection sign{{.399,.470,.407,.486},.37,1};frame.detections.push_back(sign);
 ClusterFrame scan{};scan.generation=1;scan.timestamp=2.10;
 // Projected coordinates and camera depth taken from the uploaded seq=22 sample.
 scan.diagnosticProcessedPoints={fromImage(.402949,.483713,42.206),fromImage(.402949,.472672,42.206)};
 SignPointEstimate estimate;
 auto run=[&](){return estimateSignFromPoints(camera,frame,scan,frame.detections[0],2.15,estimate);};
 check(run()&&estimate.support==2&&estimate.distance>42&&estimate.distance<44,"42 m recorded projection can produce a clearly provisional estimate");
 const auto close=[](double a,double b){return std::abs(a-b)<1e-8;};
 const auto& r=frame.detections[0].bounds;
 const Point3 expected[4]={fromImage(r.left,r.top,42.206),fromImage(r.right,r.top,42.206),fromImage(r.right,r.bottom,42.206),fromImage(r.left,r.bottom,42.206)};
 bool outlineCorrect=true;
 for(int i=0;i<4;++i)outlineCorrect &= close(estimate.outline[i].x,expected[i].x)&&close(estimate.outline[i].y,expected[i].y)&&close(estimate.outline[i].z,expected[i].z);
 check(outlineCorrect,"world outline matches known camera projection at the estimated depth");
 const auto rotatedPoint=[](double u,double v,double d){auto q=fromImage(u,v,d);return Point3{10-q.y,-7+q.x,2+q.z};};
 camera.position={10,-7,2};camera.cameraToWorld={0,0,1,1,0,0,0,1,0};
 scan.diagnosticProcessedPoints={rotatedPoint(.402949,.483713,42.206),rotatedPoint(.402949,.472672,42.206)};
 bool rotated=run();
 const Point3 rexp[4]={rotatedPoint(r.left,r.top,42.206),rotatedPoint(r.right,r.top,42.206),rotatedPoint(r.right,r.bottom,42.206),rotatedPoint(r.left,r.bottom,42.206)};
 for(int i=0;i<4 && rotated;++i)rotated &= close(estimate.outline[i].x,rexp[i].x)&&close(estimate.outline[i].y,rexp[i].y)&&close(estimate.outline[i].z,rexp[i].z);
 check(rotated,"outline accounts for translated and rotated camera pose");
 camera.position={};camera.cameraToWorld={1,0,0,0,0,-1,0,1,0};
 scan.diagnosticProcessedPoints={fromImage(.402949,.483713,42.206),fromImage(.402949,.472672,42.206)};
 auto original=scan;
 frame.detections[0].bounds={0,0,1,1};
 check(!run(),"implausibly large projected outline is rejected");frame.detections[0]=sign;
 scan.diagnosticProcessedPoints={fromImage(.402949,.483713,60.0),fromImage(.402949,.472672,60.0)};
 check(run() && estimate.distance>60 && estimate.distance<62,"synthetic sign points at 60 m can produce an estimate");scan=original;
 scan.diagnosticProcessedPoints.resize(1);check(!run(),"one point is rejected");scan=original;
 scan.diagnosticProcessedPoints.push_back(fromImage(.403,.483,110));check(run(),"far background is ignored");scan=original;
 scan.diagnosticProcessedPoints.push_back(fromImage(.402949,.483713,30));
 scan.diagnosticProcessedPoints.push_back(fromImage(.402949,.472672,30));
 check(!run(),"multiple supported depth groups are rejected as ambiguous");scan=original;
 scan.diagnosticProcessedPoints.push_back(fromImage(.7,.5,20));check(run(),"points outside the detection box do not affect estimate");scan=original;
 scan.timestamp=1.9;check(!run(),"excess camera-to-LiDAR skew is rejected");scan=original;
 frame.sequence=23;check(!run(),"wrong sequence is rejected");frame.sequence=22;
 frame.detections[0].classId=0;check(!run(),"F1 car detection cannot become sign estimate");frame.detections[0]=sign;
 frame.detections[0].confidence=.2;check(!run(),"low-confidence detections are rejected");frame.detections[0]=sign;
 camera.cameraToWorld={-1,0,0,0,1,0,0,0,1};check(!run(),"reflected pose is rejected");camera.cameraToWorld={1,0,0,0,0,-1,0,1,0};
 scan.diagnosticProcessedPoints.assign(129,fromImage(.402949,.483713,42.206));check(!run(),"overfull region is rejected");
 return failures?1:0;
}
