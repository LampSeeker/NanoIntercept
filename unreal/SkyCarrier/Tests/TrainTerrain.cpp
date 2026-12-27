// Trains the lane and height choice over relief and evaluates it on held-out courses. train_terrain.cmd builds and runs this.
#include "../Source/SkyCarrier/SurveyTerrain.h"
#include "EvolutionSearch.h"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>

using namespace formation;
using namespace formation::terrain;
namespace fs=std::filesystem;
using Kind=Brain::Kind;

struct Trial
{
	std::array<Net,Legs> grad{};
	std::array<double,Legs+1> paid{}, chance{}; // team cost and log-probability of the picks before each leg and after the last
	std::array<int,Heights> heights{};
	flight::MotionAudit audit;
	Mission end;
	Summary stats;
	double cost=0, best=0;
	bool passed=false;
};

/** The most the designer's formula allows with every camera known. Legs two and three share their lanes because of the blackout. */
static double ceiling(const Mission& m,int failed)
{
	const auto top=[&](int first,int last,int without)
	{
		double most=0;
		for (int a=0;a<Count;++a) for (int b=0;b<Count;++b) for (int d=0;d<Count;++d)
		{
			if (a==b || b==d || a==d || a==without || b==without || d==without) { continue; }
			const int who[Lanes]={a,b,d};
			double sum=0;
			for (int k=first;k<=last;++k) for (int j=0;j<Lanes;++j)
			{
				double v=0;
				for (int h=0;h<Heights;++h) { v=std::max(v,m.agents[who[j]].estimate(j*Heights+h,m.plan[k])); }
				sum+=v;
			}
			most=std::max(most,sum);
		}
		return most;
	};
	return (7*(top(0,0,-1)+top(1,2,failed))/(Legs*Lanes)-5)/2; // back to quality, at full coverage
}

static Trial fly(unsigned seed,bool hard,const Brain& brain,Protocol protocol=Protocol::LocalBids,unsigned noise=0,int failed=-1)
{
	Course c(seed,hard);
	Trial out;
	Mission& m=out.end;
	m.reset(c,seed,hard);
	m.forcedFailure=failed;
	const Mission start=m;
	c.pilot.audit=&out.audit;
	Explore explore{std::mt19937(noise)};
	// The way home has no decisions, training skips it.
	while (!m.done(c) && !(noise && c.tick==36*Hz))
	{
		const int leg=c.tick/(12*Hz);
		if (c.tick%(12*Hz)==0 && leg<Legs) { out.paid[leg]=m.cost(c); out.chance[leg]=explore.chance; explore.grad={}; }
		m.advance(c,brain,protocol,noise ? &explore : nullptr);
		if (c.tick%(12*Hz)==1 && leg<Legs) { out.grad[leg]=explore.grad; }
		if (c.tick%(12*Hz)==1 && leg<Legs) for (const auto& a:m.agents) if (a.camera && a.role>=0) { ++out.heights[a.level]; }
	}
	out.cost=m.cost(c);
	if (noise) { out.paid[Legs]=out.cost; out.chance[Legs]=explore.chance; }
	else { out.best=ceiling(start,m.failed); }
	out.stats=c.stats;
	out.passed=m.success(c);
	return out;
}

static Net fresh(unsigned seed)
{
	std::mt19937 rng(seed);
	std::normal_distribution<double> n;
	Net w{};
	for (int h=0;h<Hidden;++h)
	{
		for (int k=0;k<Inputs;++k) { w[h*(Inputs+2)+k]=.35*n(rng); }
		w[h*(Inputs+2)+Inputs]=.35*n(rng);
		w[h*(Inputs+2)+Inputs+1]=.05*n(rng);
	}
	return w;
}

static Net train(unsigned run,std::ostream& log,double& low)
{
	constexpr int Courses=64, Tries=8, Updates=800, Checks=96;
	Net w=fresh(run+1), best=w;
	Adam adam;
	low=1e9;
	for (int step=0;step<=Updates;++step)
	{
		double cost=0;
		if (step)
		{
			// Without a price on certainty it settles on the highest option, which never hits anything, before it has tried the others.
			const double heat=.1*std::pow(.05,step/double(Updates));
			std::vector<Trial> batch(Courses*Tries);
			const unsigned base=1000000+run*10000000+step*1000;
			scratch::parallel(Courses*Tries,[&](int i){ batch[i]=fly(base+i/Tries,i/Tries%2,{Kind::Network,w},Protocol::LocalBids,base+i+1); });
			// Centralised part: one team cost, compared with the other tries on the same course.
			scratch::Vector g(w.size()), move(w.size());
			for (int i=0;i<Courses*Tries;++i)
			{
				cost+=batch[i].cost/batch.size();
				for (int k=0;k<Legs;++k)
				{
					const auto rest=[&](const Trial& t){ return t.paid[Legs]-t.paid[k]+heat*(t.chance[Legs]-t.chance[k]); };
					double others=0;
					for (int j=i/Tries*Tries;j<(i/Tries+1)*Tries;++j) if (j!=i) { others+=rest(batch[j])/(Tries-1); }
					const double advantage=rest(batch[i])-others;
					for (size_t n=0;n<w.size();++n) { g[n]+=float(advantage*batch[i].grad[k][n]/batch.size()); }
				}
			}
			adam.step(move,g,.02f*float(1-.9*step/Updates));
			for (size_t n=0;n<w.size();++n) { w[n]+=move[n]; }
		}
		if (step%20) { continue; }
		std::vector<Trial> check(Checks);
		scratch::parallel(Checks,[&](int i){ check[i]=fly(150000+i,i%2,{Kind::Network,w}); });
		double avg=0, quality=0; int ok=0;
		for (const auto& t:check) { avg+=t.cost/Checks; quality+=t.end.data/Total/Checks; ok+=t.passed; }
		if (!std::isfinite(avg+cost)) { throw std::runtime_error("invalid training result"); }
		if (avg<low) { low=avg; best=w; }
		log<<run<<','<<step<<','<<cost<<','<<avg<<','<<quality<<','<<ok<<std::endl;
	}
	return best;
}

int main(int argc,char** argv)
{
	if (argc<2 || argc>3) { return 2; }
	const fs::path path(argv[1]);
	const int runs=argc==3 ? std::stoi(argv[2]) : 5;
	fs::create_directories(path);
	std::ofstream log(path/"training.csv"), table(path/"summary.csv"), cases(path/"episodes.csv");
	log<<"run,update,sampled_cost,validation_cost,validation_quality,passed_of_96\n";
	struct Arm { std::string name; Brain brain; Protocol protocol=Protocol::LocalBids; };
	// The rule gets its two numbers tuned on the same courses that pick the network.
	Brain rule{Kind::Estimate};
	double low=1e9;
	for (double over:{12.,16.,20.,24.,28.}) for (double margin=1;margin<1.35;margin+=.1)
	{
		Brain b{Kind::Estimate,{},margin,over};
		std::array<double,96> cost{};
		scratch::parallel(96,[&](int i){ cost[i]=fly(150000+i,i%2,b).cost; });
		double avg=0;
		for (double c:cost) { avg+=c/96; }
		if (avg<low) { low=avg; rule=b; }
	}
	std::printf("rule: swath %.1f times the lane, %.0f m over a mast, validation cost %.4f\n",rule.margin,rule.over,low);
	std::vector<Arm> arms={{"estimate",rule},{"high",{Kind::High}},{"untrained",{Kind::Network,fresh(1)}}};
	int leader=0;
	for (int r=0;r<runs;++r)
	{
		double check=0;
		const Net w=train(r,log,check);
		arms.push_back({"learned"+std::to_string(r),{Kind::Network,w}});
		if (r==0 || check<low) { low=check; leader=r; }
	}
	if (runs)
	{
		// The game flies the run that did best on the validation courses, not on the ones below.
		const Brain chosen=arms[3+leader].brain;
		std::printf("chosen: learned%d, validation cost %.4f\n",leader,low);
		std::ofstream out(path/"net.txt");
		for (double v:chosen.w) { out<<std::setprecision(17)<<v<<",\n"; }
		if (!out.flush()) { return 1; }
		arms.push_back({"frozen",chosen,Protocol::Frozen});
		arms.push_back({"silent",chosen,Protocol::Silent});
	}
	table<<"arm,stress,n,pass,safe,all_home,coverage,quality,best_possible,low,mid,high,charge_used,duplicates,min_gap_m,min_clearance_m,min_ground_m,max_home_error_m,min_forward_mps,peak_step_deg,bad_motion,cost\n";
	cases<<"arm,stress,seed,failed,pass,safe,coverage,quality,best_possible,clearance_m,ground_m,gap_m,charge_used,cost\n";
	constexpr int N=256;
	for (bool hard:{false,true})
	{
		std::vector<int> failed(N,-1);
		for (const auto& arm:arms)
		{
			std::vector<Trial> r(N);
			// Every arm loses the camera that the first arm lost.
			scratch::parallel(N,[&](int i){ r[i]=fly(160000+i,hard,arm.brain,arm.protocol,0,failed[i]); });
			double cover=0,quality=0,best=0,charge=0,dups=0,gap=1e9,clear=1e9,ground=1e9,miss=0,forward=1e9,peak=0,cost=0;
			int pass=0,safe=0,home=0;
			long long bad=0;
			std::array<int,Heights> level{};
			for (int i=0;i<N;++i)
			{
				const auto& t=r[i];
				const auto& m=t.end;
				const bool unharmed=t.stats.gap>2*Radius && t.stats.clear>0 && m.ground>0 && m.minCharge>0;
				failed[i]=m.failed;
				pass+=t.passed; safe+=unharmed; home+=m.returned==Count;
				cover+=m.observed/double(Total)/N; quality+=m.data/Total/N; best+=t.best/N; charge+=m.effort/Count/N; dups+=double(m.duplicates)/N; cost+=t.cost/N;
				gap=std::min(gap,t.stats.gap); clear=std::min(clear,t.stats.clear); ground=std::min(ground,m.ground); miss=std::max(miss,m.homeError);
				forward=std::min(forward,t.audit.minForward); peak=std::max(peak,t.audit.maxStepDegrees);
				bad+=t.audit.reversing+t.audit.flipped+t.audit.invalid;
				for (int h=0;h<Heights;++h) { level[h]+=t.heights[h]; }
				cases<<arm.name<<','<<hard<<','<<160000+i<<','<<m.failed<<','<<t.passed<<','<<unharmed<<','<<m.observed/double(Total)<<','<<m.data/Total<<','<<t.best<<','
					<<t.stats.clear<<','<<m.ground<<','<<t.stats.gap<<','<<m.effort/Count<<','<<t.cost<<'\n';
			}
			const double all=std::max(1,level[0]+level[1]+level[2]);
			table<<arm.name<<','<<hard<<','<<N<<','<<pass<<','<<safe<<','<<home<<','<<cover<<','<<quality<<','<<best<<','<<level[0]/all<<','<<level[1]/all<<','<<level[2]/all<<','
				<<charge<<','<<dups<<','<<gap<<','<<clear<<','<<ground<<','<<miss<<','<<forward<<','<<peak<<','<<bad<<','<<cost<<'\n';
			if (bad) { return 1; }
		}
	}
	return table.flush() && cases.flush() && log.flush() ? 0 : 1;
}
