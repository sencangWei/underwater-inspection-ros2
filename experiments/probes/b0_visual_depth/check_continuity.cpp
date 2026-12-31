#include <thread>
#include "continuity.h"
#include <cassert>
using namespace rtabmap;

int main()
{
    B0OdomHistory h;
    const Transform a = Transform::getIdentity();
    const Transform b(1.f,0.f,0.f,0.f,0.f,0.f);
    const Transform c(2.f,0.f,0.f,0.f,0.f,0.f);
    const cv::Mat info = cv::Mat::eye(6,6,CV_64F)*13;
    Link ab(1,2,Link::kNeighbor,b,info), bc(2,3,Link::kNeighbor,b,info);
    Link loop(1,3,Link::kGlobalClosure,c);
    const std::map<int,Transform> input{{1,a},{3,c}};
    std::map<int,Transform> poses=input;
    std::multimap<int,Link> edges{{1,loop}};
    h.record(&h,0,1,1,a,nullptr);
    h.record(&h,0,2,2,b,&ab);
    assert(!h.complete(&h,poses,edges)); // no partial chain
    h.record(&h,0,3,3,c,&bc);
    assert(!h.complete(&poses,poses,edges));
    assert(poses.size()==2 && edges.size()==1);
    assert(h.complete(&h,poses,edges));
    assert(poses.size()==3 && poses.at(2).x()==1.f && edges.size()==3);
    assert(edges.find(2)->second.infMatrix().at<double>(0,0)==13.);
    assert(!h.complete(&h,poses,edges) && edges.size()==3);
    poses=input;
    edges={{1,loop}};
    h.record(&h,1,3,4,c,&bc);
    assert(!h.complete(&h,poses,edges));
    h.record(&h,1,1,5,a,nullptr);
    Link bad(1,2,Link::kGlobalClosure,b);
    h.record(&h,1,2,6,b,&bad);
    h.record(&h,1,3,7,c,&bc);
    assert(!h.complete(&h,poses,edges));
    h.record(&h,1,1,8,a,nullptr);
    h.record(&h,1,2,9,b,&ab);
    h.record(&h,1,3,7,c,&bc); // clock reset
    assert(!h.complete(&h,poses,edges));
    assert(poses.size()==2 && edges.size()==1);

    // The ROS executor may dispatch successive frames to different workers.
    Link jump(2,5,Link::kNeighbor,b,info);
    std::thread([&]{ b0History.record(&h,0,1,1,a,nullptr); }).join();
    std::thread([&]{ b0History.record(&h,0,2,2,b,&ab); }).join();
    std::thread([&]{ b0History.record(&h,0,5,3,c,&jump); }).join();
    poses={{1,a},{5,c}};
    edges.clear();
    assert(b0History.complete(&h,poses,edges));
    assert(poses.size()==3 && poses.count(2) && !poses.count(3) && !poses.count(4));
    assert(edges.size()==2 && edges.find(2)->second.to()==5);
    poses={{1,a},{5,c}};
    edges={{5,Link(5,1,Link::kNeighborMerged,c.inverse())}};
    assert(!b0History.complete(&h,poses,edges));
    assert(poses.size()==2 && edges.size()==1);
}
