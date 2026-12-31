#include "consistent.h"
#include <cassert>
using namespace rtabmap;

int main() {
    Signature first(1,0), second(2,0), other(3,1);
    std::multimap<int,int> words;
    std::vector<cv::KeyPoint> kp(20);
    std::vector<cv::Point3f> points(20,cv::Point3f(5,0,0));
    for(int i=0;i<20;++i) words.emplace(i+1,i);
    first.setWords(words,kp,points,cv::Mat());
    second.setWords(words,kp,points,cv::Mat());
    assert(b0Distant(&first,&second));
    assert(!b0Distant(nullptr,&second) && !b0Distant(&first,&other));
    for(int i=0;i<3;++i) points[i].x=2;
    second.setWords(words,kp,points,cv::Mat());
    assert(!b0Distant(&first,&second));
    auto run = [](float dx, float yaw, bool connected, Link::Type kind, bool reverse, bool far=true) {
        std::multimap<int,Link> links;
        Transform step(.5f,0.f,0.f,0.f,0.f,0.f);
        links.emplace(1,Link(1,3,Link::kNeighbor,step));
        if(connected) links.emplace(3,Link(3,4,Link::kNeighbor,step));
        Link obs(1,4,kind,Transform(1.f+dx,0.f,0.f,0.f,0.f,yaw));
        if(reverse) obs=obs.inverse();
        auto it=links.emplace(obs.from(),obs);
        const auto n=links.size();
        b0WeightLoops(links, [far](int,int){return far;});
        assert(n==links.size() && obs.infMatrix().at<double>(0,0)==1.);
        for(auto i=links.begin();i!=links.end();++i)
            if(i!=it) assert(i->second.infMatrix().at<double>(0,0)==1.);
        return it->second.infMatrix().at<double>(0,0);
    };
    const auto loop=Link::kGlobalClosure;
    const auto w=run(.2f,.03f,true,loop,false);
    assert(run(.2f,.03f,true,loop,false,false)==1.);
    assert(w>0 && w<1);
    assert(std::abs(w-run(.2f,.03f,true,loop,true))<.001);
    assert(run(.01f,.001f,true,loop,false)==1.);
    assert(run(.2f,.001f,true,loop,false)==1.);
    assert(run(.01f,.03f,true,loop,false)==1.);
    assert(run(.2f,.03f,false,loop,false)==1.);
    assert(run(.2f,.03f,true,Link::kLocalSpaceClosure,false)==1.);
}
