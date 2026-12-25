#include "../kdtree/KDTree.h"
#include "../bvh/BVH.h"
#include "../scene/SceneGenerator.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

using namespace rt;
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double,std::milli>(b-a).count();
}
static double median(std::vector<double> v) {
    std::sort(v.begin(),v.end());
    return v[v.size()/2];
}
static bool same(const std::optional<Hit>& a, const std::optional<Hit>& b) {
    return bool(a)==bool(b) && (!a || (a->t==b->t && a->objectId==b->objectId &&
        a->normal.x==b->normal.x && a->normal.y==b->normal.y && a->normal.z==b->normal.z));
}
int main(int argc, char** argv) {
    const int rayCount = argc>1 ? std::stoi(argv[1]) : 2048;
    const int repeats = argc>2 ? std::stoi(argv[2]) : 3;
    const std::string workload = argc>3 ? argv[3] : "camera";
    if (workload != "camera" && workload != "focused") return 2;
    if (rayCount <= 0 || repeats <= 0 || repeats%2 == 0) return 2;
    std::mt19937 rng(1234);
    std::uniform_real_distribution<double> u(-50,50);
    std::vector<Ray> rays;
    for(int i=0;i<rayCount;++i) {
        Vec3 from{u(rng)*0.25,u(rng)*0.25,-150};
        Vec3 target{u(rng),u(rng),u(rng)};
        if (workload == "focused") target = target * 0.01;
        rays.push_back({from,target-from});
    }
    std::cout << "workload,scene,objects,rays,repeats,algorithm,build_ms,query_ms,speedup,"
                 "node_visits,box_tests,split_tests,primitive_tests,hits,mismatches\n";
    std::cout << std::fixed << std::setprecision(6);
    const std::array<SceneType,4> types{SceneType::Uniform,SceneType::Clustered,SceneType::Grid,SceneType::Overlapping};
    const std::array<const char*,4> names{"Uniform","Clustered","Grid","Overlapping"};
    for(std::size_t s=0;s<types.size();++s) for(std::size_t n : {100u,1000u,10000u}) {
        if (workload == "focused" && types[s] != SceneType::Overlapping) continue;
        auto scene=generateScene(types[s],n,42);
        BruteForce baseline; BVH bvh; KDTree kd;
        std::array<Accelerator*,3> alg{&baseline,&bvh,&kd};
        std::array<const char*,3> labels{"BruteForce","BVH","KDTree"};
        std::vector<std::optional<Hit>> expected;
        baseline.build(scene);
        for(const auto& ray:rays) {
            Statistics stats; expected.push_back(baseline.intersect(ray,{},stats));
        }
        std::array<std::vector<double>,3> buildTimes, queryTimes;
        std::array<Statistics,3> counters{};
        std::array<std::size_t,3> hits{}, mismatches{};
        for(int repeat=0;repeat<repeats;++repeat) {
            // Rotate order to reduce systematic warm-cache bias.
            for(int offset=0;offset<3;++offset) {
                const int a=(offset+repeat)%3;
                auto start=Clock::now(); alg[a]->build(scene); auto end=Clock::now();
                buildTimes[a].push_back(ms(start,end));
                Statistics stats;
                std::vector<std::optional<Hit>> result(rays.size());
                start=Clock::now();
                for(std::size_t i=0;i<rays.size();++i) result[i]=alg[a]->intersect(rays[i],{},stats);
                end=Clock::now();
                queryTimes[a].push_back(ms(start,end));
                std::size_t hitCount=0, mismatch=0;
                for(std::size_t i=0;i<result.size();++i) {
                    hitCount+=bool(result[i]); mismatch+=!same(result[i],expected[i]);
                }
                if(repeat==0) { counters[a]=stats; hits[a]=hitCount; }
                mismatches[a]+=mismatch;
            }
        }
        const double base=median(queryTimes[0]);
        for(int a=0;a<3;++a) {
            const auto& c=counters[a]; const double t=median(queryTimes[a]);
            std::cout<<workload<<','<<names[s]<<','<<n<<','<<rayCount<<','<<repeats<<','<<labels[a]<<','
                     <<median(buildTimes[a])<<','<<t<<','<<base/t<<','<<c.nodeVisits<<','<<c.boxTests<<','
                     <<c.splitTests<<','<<c.primitiveTests<<','<<hits[a]<<','<<mismatches[a]<<'\n';
            if(mismatches[a]) throw std::runtime_error("benchmark mismatch");
        }
        std::cout.flush();
    }
}

