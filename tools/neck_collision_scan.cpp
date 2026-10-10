// Standalone: g++ -O3 -std=c++17 -pthread tools/neck_collision_scan.cpp -o neck_collision_scan.exe
// No robot communication. 2-degree grid; 24 threads = 6 per routing.
// Bottom: roll^2+pitch^2 <= 30^2, yaw=0.
// Top: roll/yaw in [-30,30], pitch in [0,30].
// Geometry snapshot from include/kinematyka.h (2026-09-27), millimetres.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

struct V {
    double x,y,z;

    V operator+(V b)const{
        return{x+b.x,y+b.y,z+b.z};
    }

    V operator-(V b)const{
        return{x-b.x,y-b.y,z-b.z};
    }

    V operator*(double s)const{
        return{x*s,y*s,z*s};
    }
};

double dot(V a,V b){
    return a.x*b.x+a.y*b.y+a.z*b.z;
}

V cross(V a,V b){
    return{
        a.y*b.z-a.z*b.y,
        a.z*b.x-a.x*b.z,
        a.x*b.y-a.y*b.x
    };
}

double norm2(V a){
    return dot(a,a);
}

double clamp(double t){
    return std::max(0.0,std::min(1.0,t));
}

struct Rotation {
    V rows[3];

    V apply(V v)const{
        return{
            dot(rows[0],v),
            dot(rows[1],v),
            dot(rows[2],v)
        };
    }

    V inverse(V v)const{
        return rows[0]*v.x+
               rows[1]*v.y+
               rows[2]*v.z;
    }
};

Rotation rotation(int r,int p,int y){
    constexpr double rad=3.14159265358979323846/180;

    double cr=cos(r*rad),
           sr=sin(r*rad),
           cp=cos(p*rad),
           sp=sin(p*rad),
           cy=cos(y*rad),
           sy=sin(y*rad);

    return {{
        {
            cy*cp,
            cy*sp*sr-sy*cr,
            cy*sp*cr+sy*sr
        },
        {
            sy*cp,
            sy*sp*sr+cy*cr,
            sy*sp*cr-cy*sr
        },
        {
            -sp,
            cp*sr,
            cp*cr
        }
    }};
}

constexpr std::array<V,6> base={{
    {40.026f,40.958f,0},
    {40.026f,-40.958f,0},
    {-39.964f,40.958f,0},
    {-39.964f,-40.958f,0},
    {-40.005f,6.938f,0},
    {-40.005f,-6.938f,0}
}};

constexpr std::array<V,6> head={{
    {37.054f,4.984f,107},
    {37.054f,-4.984f,107},
    {37.054f,40.989f,107},
    {37.054f,-40.989f,107},
    {-42.334f,19.934f,107},
    {-42.334f,-19.934f,107}
}};

constexpr V j1{0,0,0},
            j2{0,0,107};

constexpr int maps[4][6]={
    {0,1,2,3,4,5},
    {4,5,2,3,0,1},
    {4,5,0,1,2,3},
    {4,5,1,0,3,2}
};

const char* names[]={
    "Obecnie",
    "Poprzednia propozycja",
    "B2-B4 i B3-B1",
    "B4-B1 i B3-B2"
};

double pointSegment2(V p,V a,V b){
    V u=b-a;
    double n=norm2(u);

    return norm2(
        p-(a+u*(n>0?clamp(dot(p-a,u)/n):0))
    );
}

double segment2(V a,V b,V c,V d){
    double best=std::min({
        pointSegment2(a,c,d),
        pointSegment2(b,c,d),
        pointSegment2(c,a,b),
        pointSegment2(d,a,b)
    });

    V u=b-a,
      v=d-c,
      w=a-c,
      n=cross(u,v);

    double den=norm2(n);

    double s=dot(cross(v,w),n),
           t=dot(cross(u,w),n);

    if(
        den>0 &&
        s>=0 && s<=den &&
        t>=0 && t<=den
    ){
        double q=dot(w,n);
        best=std::min(best,q*q/den);
    }

    return best;
}

// Finite solid cylinder, radius 5,
// flat caps z=0 and z=107,
// in bottom-joint frame.

double pointCylinder2(V p){
    double dr=std::max(
        0.0,
        std::hypot(p.x,p.y)-5.0
    );

    double dz=std::max({
        0.0,
        -p.z,
        p.z-107.0
    });

    return dr*dr+dz*dz;
}

bool cylinderHit(V a,V b){
    // Bounding capsule is only a rejection test.
    // Cylinder ends remain flat.

    if(segment2(a,b,j1,j2)>=36.0)
        return false;

    V u=b-a;

    auto f=[&](double t){
        return pointCylinder2(a+u*t);
    };

    if(f(0)<1 || f(1)<1)
        return true;

    constexpr double g=0.6180339887498948482;

    double lo=0,
           hi=1,
           x=1-g,
           y=g,
           fx=f(x),
           fy=f(y);

    // Squared distance to convex cylinder is convex along AB.

    for(int k=0;k<64;++k){
        if(std::min(fx,fy)<1)
            return true;

        if(fx<=fy){
            hi=y;
            y=x;
            fy=fx;
            x=hi-g*(hi-lo);
            fx=f(x);
        }
        else{
            lo=x;
            x=y;
            fx=fy;
            y=lo+g*(hi-lo);
            fy=f(y);
        }
    }

    return std::min(fx,fy)<1;
}

struct Hits{
    bool cables=false,
         support=false;
};

Hits inspect(
    const std::array<V,6>& a,
    const std::array<V,6>& h,
    int variant
){
    std::array<V,6>b;

    for(int i=0;i<6;++i)
        b[i]=h[maps[variant][i]];

    Hits hit;

    for(int i=0;i<6 && !hit.support;++i)
        hit.support=cylinderHit(a[i],b[i]);

    for(int i=0;i<5 && !hit.cables;++i)
        for(int k=i+1;k<6;++k)
            if(segment2(a[i],b[i],a[k],b[k])<1){
                hit.cables=true;
                break;
            }

    return hit;
}

struct Counter{
    std::mutex mutex;

    uint64_t done=0,
             any=0,
             cables=0,
             support=0;
};

void selfTest(){
    auto require=[](bool ok){
        if(!ok)
            throw std::runtime_error(
                "Geometry self-test failed"
            );
    };

    require(
        segment2(
            {0,0,0},{2,0,0},
            {1,-1,0},{1,1,0}
        )<1e-20
    );

    require(
        std::abs(
            segment2(
                {0,0,0},{1,0,0},
                {2,-1,0},{2,1,0}
            )-1
        )<1e-12
    );

    require(
        std::abs(
            segment2(
                {0,0,0},{2,0,0},
                {0,2,0},{2,2,0}
            )-4
        )<1e-12
    );

    require(
        cylinderHit(
            {5.5,0,10},
            {5.5,0,90}
        )
    );

    require(
        !cylinderHit(
            {6.1,0,10},
            {6.1,0,90}
        )
    );

    require(
        !cylinderHit(
            {6,0,10},
            {6,0,90}
        )
    );

    require(
        cylinderHit(
            {0,0,107.5},
            {0,0,108}
        )
    );

    require(
        !cylinderHit(
            {5.8,0,107.8},
            {5.8,0,108}
        )
    );

    require(
        cylinderHit(
            {-10,0,50},
            {10,0,50}
        )
    );

    auto R=rotation(20,-12,18);

    V q{1,2,3};

    require(
        norm2(
            R.inverse(R.apply(q))-q
        )<1e-24
    );

    for(int v=0;v<4;++v){
        auto h=inspect(base,head,v);

        require(
            (h.cables||h.support)==(v!=0)
        );
    }

    std::cout<<"Geometry self-tests passed.\n";
}

int main(int argc,char**argv){
    bool pause=true;
    uint64_t limit=UINT64_MAX;

    try{

        for(int i=1;i<argc;++i){
            std::string arg=argv[i];

            if(arg=="--no-pause")
                pause=false;

            else if(arg=="--self-test"){
                selfTest();
                return 0;
            }

            else if(arg=="--limit" && i+1<argc)
                limit=std::stoull(argv[++i]);

            else
                throw std::runtime_error(
                    "Usage: neck_collision_scan "
                    "[--limit poses_per_variant] "
                    "[--no-pause] [--self-test]"
                );
        }

        std::vector<Rotation> lower;
        std::vector<std::array<V,6>> upper;

        // ============================================================
        // DOLNY PRZEGUB
        //
        // BEZ ZMIAN:
        // roll^2 + pitch^2 <= 30^2
        // yaw = 0
        // pitch nadal od -30 do +30
        // ============================================================

        for(int p=-30;p<=30;p+=2){
            for(int r=-30;r<=30;r+=2){

                if(r*r+p*p>900)
                    continue;

                lower.push_back(
                    rotation(r,p,0)
                );
            }
        }

        // ============================================================
        // GORNY PRZEGUB
        //
        // Jedyna istotna zmiana:
        //
        // bylo:
        // p = -30 ... +30
        //
        // jest:
        // p = 0 ... +30
        //
        // czyli nie badamy wychylenia do tylu.
        // ============================================================

        // Zero first.

        {
            auto R=rotation(0,0,0);

            std::array<V,6> h;

            for(int i=0;i<6;++i)
                h[i]=j2+R.apply(head[i]-j2);

            upper.push_back(h);
        }

        for(int y=-30;y<=30;y+=2){

            for(int p=0;p<=30;p+=2){

                for(int r=-30;r<=30;r+=2){

                    if(!(r||p||y))
                        continue;

                    auto R=rotation(r,p,y);

                    std::array<V,6> h;

                    for(int i=0;i<6;++i)
                        h[i]=
                            j2+
                            R.apply(
                                head[i]-j2
                            );

                    upper.push_back(h);
                }
            }
        }

        const uint64_t full=
            uint64_t(lower.size())*
            upper.size();

        const uint64_t total=
            std::min(full,limit);

        if(
            lower.size()!=709 ||
            upper.size()!=15376 ||
            full!=10901584
        )
            throw std::runtime_error(
                "Unexpected workspace grid size"
            );

        std::cout
            <<"24 watki, po 6 na wariant. "
            <<"Krok 2 stopnie, prog < 1 mm, "
            <<"walek J1-J2: fi 10 mm.\n"

            <<"Dol: roll^2+pitch^2 <= 30^2, "
            <<"yaw=0.\n"

            <<"Gora: roll/yaw po +/-30 stopni, "
            <<"pitch 0..30 stopni.\n"

            <<"Pozycji na wariant: "
            <<total
            <<" (pelna siatka: "
            <<full
            <<").\n";

        for(int v=0;v<4;++v){
            auto h=inspect(base,head,v);

            std::cout
                <<names[v]
                <<" / zero: linki="
                <<h.cables
                <<", podpora="
                <<h.support
                <<'\n';
        }

        std::array<Counter,4>counts;

        std::atomic<int>finished{0};

        std::vector<std::thread>threads;

        threads.reserve(24);

        auto start=
            std::chrono::steady_clock::now();

        for(int v=0;v<4;++v){

            for(int worker=0;worker<6;++worker){

                threads.emplace_back(
                    [&,v,worker]{

                    uint64_t done=0,
                             any=0,
                             cables=0,
                             support=0;

                    auto publish=[&]{

                        std::lock_guard<std::mutex>
                            lock(counts[v].mutex);

                        counts[v].any+=any;
                        counts[v].cables+=cables;
                        counts[v].support+=support;
                        counts[v].done+=done;

                        done=any=cables=support=0;
                    };

                    // Work in fixed-size chunks so all six workers
                    // also participate in short tests.

                    constexpr uint64_t chunkSize=2048;

                    for(
                        uint64_t begin=
                            worker*chunkSize;

                        begin<total;

                        begin+=6*chunkSize
                    ){
                        uint64_t previous=UINT64_MAX;

                        std::array<V,6>a;

                        for(
                            uint64_t index=begin;

                            index<
                            std::min(
                                total,
                                begin+chunkSize
                            );

                            ++index
                        ){
                            uint64_t bi=
                                index/upper.size();

                            uint64_t ti=
                                index%upper.size();

                            // Rigidly rotate entire problem back:
                            // support is always the z cylinder.

                            if(bi!=previous){

                                for(int i=0;i<6;++i)
                                    a[i]=
                                        j1+
                                        lower[bi].inverse(
                                            base[i]-j1
                                        );

                                previous=bi;
                            }

                            auto hit=
                                inspect(
                                    a,
                                    upper[ti],
                                    v
                                );

                            ++done;

                            any+=
                                (
                                    hit.cables||
                                    hit.support
                                );

                            cables+=hit.cables;
                            support+=hit.support;
                        }

                        publish();
                    }

                    ++finished;
                });
            }
        }

        auto report=[&]{

            double elapsed=
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now()-
                    start
                ).count();

            double longest=0;

            bool known=true;

            std::cout
                <<"\nCzas: "
                <<std::fixed
                <<std::setprecision(1)
                <<elapsed
                <<" s\n";

            for(int v=0;v<4;++v){

                uint64_t n,
                         any,
                         cables,
                         support;

                {
                    std::lock_guard<std::mutex>
                        lock(counts[v].mutex);

                    n=counts[v].done;
                    any=counts[v].any;
                    cables=counts[v].cables;
                    support=counts[v].support;
                }

                double eta=
                    n
                    ? elapsed*
                      double(total-n)/n
                    : 0;

                known&=n>0;

                longest=
                    std::max(
                        longest,
                        eta
                    );

                std::cout
                    <<names[v]
                    <<": "
                    <<n
                    <<'/'
                    <<total
                    <<" ("
                    <<(
                        total
                        ?100.0*n/total
                        :100
                    )
                    <<"%), pozostalo "
                    <<total-n
                    <<", kolizje="
                    <<any
                    <<", linka-linka="
                    <<cables
                    <<", linka-podpora="
                    <<support
                    <<'\n';
            }

            if(known)
                std::cout
                    <<"Szacowany czas do konca: "
                    <<longest/60
                    <<" min ("
                    <<longest/3600
                    <<" h).\n";

            else
                std::cout
                    <<"Szacowanie czasu: "
                    <<"oczekiwanie na pierwsze partie.\n";

            std::cout.flush();
        };

        auto next=
            start+
            std::chrono::seconds(5);

        while(finished<24){

            std::this_thread::sleep_for(
                std::chrono::milliseconds(100)
            );

            if(
                std::chrono::steady_clock::now()>=next
            ){
                report();

                next=
                    std::chrono::steady_clock::now()+
                    std::chrono::seconds(5);
            }
        }

        for(auto&t:threads)
            t.join();

        report();

        std::cout
            <<(
                total==full
                ?"PELNY PRZEGLAD ZAKONCZONY.\n"
                :"TEST CZESCIOWY - nie jest wynikiem calego zakresu.\n"
            );

        std::cout
            <<"Kategorie kolizji moga sie pokrywac; "
            <<"kolizje laczne licza pozycje tylko raz.\n";
    }
    catch(const std::exception&e){

        std::cerr
            <<e.what()
            <<'\n';

        return 1;
    }

    if(pause){
        std::cout
            <<"Enter zamyka program."
            <<std::endl;

        std::cin.get();
    }
}