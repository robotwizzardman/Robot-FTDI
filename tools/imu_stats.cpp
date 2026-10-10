// Standalone, read-only analysis of imu_debug.csv. No robot/library dependencies.
// g++ -std=c++17 -O2 tools/imu_stats.cpp -o imu_stats.exe
// imu_stats.exe [file.csv] [seconds_to_skip_per_session=0]
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <algorithm>
#include <limits>
using Vec=std::array<double,3>;
struct Stats {
    size_t n=0;
    Vec mean{}, lo{}, hi{};
    std::array<Vec,3> m2{};
    void add(const Vec& x) {
        if(!n) lo=hi=x;
        Vec delta{}; ++n;
        for(int i=0;i<3;++i) {delta[i]=x[i]-mean[i];mean[i]+=delta[i]/n;lo[i]=std::min(lo[i],x[i]);hi[i]=std::max(hi[i],x[i]);}
        for(int i=0;i<3;++i) for(int j=0;j<3;++j) m2[i][j]+=delta[i]*(x[j]-mean[j]);
    }
    double cov(int i,int j) const {return n>1?m2[i][j]/(n-1):std::numeric_limits<double>::quiet_NaN();}
};
static std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> out;std::string part;bool quote=false;
    for(size_t i=0;i<line.size();++i) {
        char c=line[i];
        if(c=='"') {if(quote && i+1<line.size() && line[i+1]=='"') {part+='"';++i;} else quote=!quote;}
        else if(c==',' && !quote) {out.push_back(part);part.clear();}
        else if(c!='\r') part+=c;
    }
    if(quote) throw std::runtime_error("Unclosed CSV quote");
    out.push_back(part);return out;
}
static double number(const std::string& s) {
    size_t end=0;double v=std::stod(s,&end);
    if(end!=s.size()) throw std::runtime_error("Invalid number: "+s);
    return v;
}
static const std::array<std::string,8> groups={{"raw_robot","mag_scaled","mag_calibrated","mag_kalman","mag_kalman_calibrated","accel_g","gyro_dps","orientation_deg"}};
struct Run {
    size_t rows=0, skipped=0, badRead=0, repeats=0, adjacent=0;
    double first=0, last=0, previousTime=0;
    bool timed=false, rawValid=false, anglesValid=false;
    Vec rawPrevious{}, anglePrevious{}, angleUnwrapped{};
    Stats intervals;
    std::array<Stats,8> stats;
    std::array<std::vector<Vec>,8> samples;
    std::map<long long,std::array<Stats,8>> windows;
};
static void vectorOut(const Vec& x) {for(double v:x) std::cout<<std::setw(14)<<v;std::cout<<'\n';}
int main(int argc,char** argv) {
    struct PauseOnExit {
        ~PauseOnExit() {
            std::cout << "\nNacisnij Enter, aby zamknac..." << std::flush;
            std::string input;
            std::getline(std::cin, input);
        }
    } pauseOnExit;
    try {
        if(argc>3 || (argc>1 && std::string(argv[1])=="--help")) {
            std::cout<<"Usage: imu_stats.exe [imu_debug.csv] [skip_seconds=0]\n";return argc>3?1:0;
        }
        const double skip=argc>2?number(argv[2]):0;
        if(!std::isfinite(skip)||skip<0) throw std::runtime_error("skip_seconds must be finite and nonnegative");
        std::ifstream f(argc>1?argv[1]:"imu_debug.csv");
        if(!f) throw std::runtime_error("Cannot open input CSV");
        std::string line;if(!std::getline(f,line)) throw std::runtime_error("Empty file");
        const auto header=split(line);std::map<std::string,size_t> columns;
        for(size_t i=0;i<header.size();++i) columns[header[i]]=i;
        auto column=[&](const std::string& name) {auto it=columns.find(name);if(it==columns.end()) throw std::runtime_error("Missing column: "+name);return it->second;};
        const auto session=column("session_unix_ms"), revision=column("online_revision"), sensor=column("sensor"), time=column("time_ms"), valid=column("read_ok");
        std::array<std::array<size_t,3>,8> indices{};
        for(int g=0;g<8;++g) for(int a=0;a<3;++a) indices[g][a]=column(groups[g]+"_"+std::string(1,"xyz"[a]));
        std::map<std::string,Run> runs;size_t malformed=0,lineNumber=1;
        while(std::getline(f,line)) {
            ++lineNumber;
            if(line.empty()) continue;
            try {
                const auto fields=split(line);
                if(fields.size()!=header.size()) throw std::runtime_error("Wrong field count");
                const double t=number(fields[time]);const double ok=number(fields[valid]);
                if(!std::isfinite(t) || (ok!=0 && ok!=1)) throw std::runtime_error("Invalid time/read_ok");
                std::array<Vec,8> values{};
                for(int g=0;g<8;++g) for(int a=0;a<3;++a) values[g][a]=number(fields[indices[g][a]]);
                auto& r=runs[fields[session]+" / online="+fields[revision]+" / "+fields[sensor]];
                if(!r.rows) r.first=t;
                if(r.rows && t<r.last) throw std::runtime_error("Non-monotonic timestamp");
                ++r.rows;r.last=t;
                if(t-r.first<skip*1000) {++r.skipped;continue;}
                if(r.timed) {double dt=t-r.previousTime;r.intervals.add({dt,dt,dt});}
                r.previousTime=t;r.timed=true;
                if(!ok) {++r.badRead;r.rawValid=r.anglesValid=false;continue;}
                for(int g=0;g<8;++g) {
                    Vec x=values[g];bool finite=true;for(double v:x) finite &= std::isfinite(v);
                    if(!finite) {if(g==0)r.rawValid=false;if(g==7)r.anglesValid=false;continue;}
                    if(g==0) {if(r.rawValid) {++r.adjacent;if(x==r.rawPrevious)++r.repeats;}r.rawPrevious=x;r.rawValid=true;}
                    if(g==7) {
                        if(!r.anglesValid) r.angleUnwrapped=x;
                        else for(int a=0;a<3;++a) r.angleUnwrapped[a]+=std::remainder(x[a]-r.anglePrevious[a],360.0);
                        r.anglePrevious=x;r.anglesValid=true;x=r.angleUnwrapped;
                    }
                    r.stats[g].add(x);
                    r.samples[g].push_back(x);
                    r.windows[static_cast<long long>((t-r.first-skip*1000)/10000)][g].add(x);
                }
            } catch(const std::exception& e) {++malformed;if(malformed<=5) std::cerr<<"Skipped line "<<lineNumber<<": "<<e.what()<<'\n';}
        }
        if(f.bad()) throw std::runtime_error("Input read failure");
        std::cout<<std::fixed<<std::setprecision(6);
        std::cout<<"Sample variance/covariance: denominator n-1. XYZ; angles are unwrapped roll/pitch/yaw.\n"
                 <<"mag_scaled units: firmware scaling (not assumed uT). Covariance uses squared input units.\n";
        for(const auto& entry:runs) {
            const Run& r=entry.second;
            std::cout<<"\n=== "<<entry.first<<" ===\nrows="<<r.rows<<" skipped_start="<<r.skipped<<" bad_read="<<r.badRead<<" duration_s="<<(r.last-r.first)/1000<<'\n';
            if(r.intervals.n) std::cout<<"dt_ms mean/min/max="<<r.intervals.mean[0]<<" / "<<r.intervals.lo[0]<<" / "<<r.intervals.hi[0]<<"; mean Hz="<<(r.intervals.mean[0]>0?1000/r.intervals.mean[0]:0)<<'\n';
            std::cout<<"Identical adjacent raw magnetic XYZ="<<r.repeats<<" / "<<r.adjacent<<'\n';
            for(int g=0;g<8;++g) {
                const Stats& s=r.stats[g];std::cout<<"\n"<<groups[g]<<" n="<<s.n<<'\n';if(!s.n)continue;
                std::cout<<"mean: ";vectorOut(s.mean);
                Vec variance{},sd{};for(int a=0;a<3;++a) {variance[a]=s.cov(a,a);sd[a]=std::sqrt(variance[a]);}
                std::cout<<"var:  ";vectorOut(variance);std::cout<<"std:  ";vectorOut(sd);
                std::cout<<"min:  ";vectorOut(s.lo);std::cout<<"max:  ";vectorOut(s.hi);
                std::cout<<"covariance:\n";for(int i=0;i<3;++i)vectorOut({s.cov(i,0),s.cov(i,1),s.cov(i,2)});
                std::cout<<"correlation (nan = undefined):\n";
                for(int i=0;i<3;++i) {Vec row{};for(int j=0;j<3;++j)row[j]=sd[i]>0&&sd[j]>0?s.cov(i,j)/(sd[i]*sd[j]):std::numeric_limits<double>::quiet_NaN();vectorOut(row);}
                Stats windowMeans;for(const auto& window:r.windows)if(window.second[g].n>=2)windowMeans.add(window.second[g].mean);
                if(windowMeans.n) {std::cout<<"10s-window means min: ";vectorOut(windowMeans.lo);std::cout<<"10s-window means max: ";vectorOut(windowMeans.hi);}
            }
        }
        std::cout<<"\nMalformed rows skipped: "<<malformed<<'\n';
        if(runs.empty()) throw std::runtime_error("No usable rows");
        std::cout<<"\n=== Absolute deviation from mean (X / Y / Z; original units) ===\n";
        for(const auto& entry:runs) {
            std::cout<<"\n"<<entry.first<<'\n';
            for(int g=0;g<8;++g) {
                const Stats& s=entry.second.stats[g];
                std::cout<<groups[g]<<": ";
                if(!s.n) {std::cout<<"no data\n";continue;}
                Vec deviation{};
                for(int a=0;a<3;++a)
                    deviation[a]=std::max(std::abs(s.lo[a]-s.mean[a]),std::abs(s.hi[a]-s.mean[a]));
                Vec minimum=deviation;
                for(const Vec& sample:entry.second.samples[g])
                    for(int a=0;a<3;++a)
                        minimum[a]=std::min(minimum[a],std::abs(sample[a]-s.mean[a]));
                std::cout<<"\n  min: ";vectorOut(minimum);
                std::cout<<"  max: ";vectorOut(deviation);
            }
        }
        std::cout<<"\n=== Autocorrelation k=0..10 (X / Y / Z) ===\n"
                 <<"k counts accepted samples, not milliseconds; invalid samples are omitted.\n"
                 <<"ACF(k) = sum[(x[i]-mean)*(x[i+k]-mean)] / sum[(x[i]-mean)^2].\n"
                 <<"nan = zero variance or insufficient samples; timing may be irregular.\n";
        for(const auto& entry:runs) {
            std::cout<<"\n"<<entry.first<<'\n';
            for(int g=0;g<8;++g) {
                const Stats& s=entry.second.stats[g];
                const auto& samples=entry.second.samples[g];
                std::cout<<groups[g]<<" n="<<s.n<<'\n';
                if(!s.n) {std::cout<<"no data\n";continue;}
                Vec denominator{};
                for(const Vec& sample:samples)
                    for(int a=0;a<3;++a) {
                        const double d=sample[a]-s.mean[a];
                        denominator[a]+=d*d;
                    }
                for(size_t k=0;k<=10;++k) {
                    Vec correlation{},numerator{};
                    for(size_t i=k;i<samples.size();++i)
                        for(int a=0;a<3;++a)
                            numerator[a]+=(samples[i-k][a]-s.mean[a])*(samples[i][a]-s.mean[a]);
                    for(int a=0;a<3;++a)
                        correlation[a]=k<samples.size() && denominator[a]>0
                            ?numerator[a]/denominator[a]:std::numeric_limits<double>::quiet_NaN();
                    std::cout<<"  k="<<std::setw(2)<<k<<": ";vectorOut(correlation);
                }
            }
        }
        return 0;
    } catch(const std::exception& e) {std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}
}
