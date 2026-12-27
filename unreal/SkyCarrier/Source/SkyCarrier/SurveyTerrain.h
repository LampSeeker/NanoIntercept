#pragma once
#include "SurveyTeam.h"

// The survey task over real relief: every drone picks a lane and a height. Same clock, radio and failure as SurveyTeam.h.
namespace formation::terrain
{
using team::Bid;
using team::Lanes;
using team::Markers;
using team::Protocol;
using team::Total;
constexpr int Legs=3, Heights=3, Options=Lanes*Heights, Inputs=10, Hidden=16;
constexpr double Above[Heights]={45,80,125}, Transit=125; // m over the ground
constexpr double Ahead=1.5; // s, about what the height loop needs to answer
constexpr double Slope=8; // s of flight from the relief of one leg to the next
constexpr double Sink=5; // m/s below the present climb rate
constexpr double Spread=.35; // of the announced bid while training, the policy gradient needs a noisy action
using Net=std::array<double,Hidden*(Inputs+2)>; // per hidden unit: input weights, bias, output weight
using View=std::array<double,Inputs>;

inline double smooth(double t) { t=std::clamp(t,0.,1.); return t*t*(3-2*t); }
/** Vertical speed that still stops at the height asked for. A climb ends on gravity alone, a descent on the wings. */
inline double approach(double error)
{
	const double e=std::abs(error);
	return std::copysign(std::min({.65*e,std::sqrt((error>0 ? 8 : 16)*e),42.}),error);
}
/** Half the width a camera covers. A wide swath spreads the same pixels over more ground. */
inline double sharpness(double swath) { return std::clamp(1.1-swath/130,.1,1.); }

inline double score(const Net& w, const View& in, double push=0, Net* grad=nullptr)
{
	double out=0;
	for (int h=0;h<Hidden;++h)
	{
		const double* u=&w[h*(Inputs+2)];
		double sum=u[Inputs];
		for (int k=0;k<Inputs;++k) { sum+=u[k]*in[k]; }
		const double y=std::tanh(sum);
		out+=u[Inputs+1]*y;
		if (grad)
		{
			double* g=&(*grad)[h*(Inputs+2)];
			const double back=push*u[Inputs+1]*(1-y*y);
			for (int k=0;k<Inputs;++k) { g[k]+=back*in[k]; }
			g[Inputs]+=back;
			g[Inputs+1]+=push*y;
		}
	}
	return out;
}

/** Only training explores. The game and the evaluation pass none and take the best score. */
struct Explore
{
	std::mt19937 rng;
	Net grad{};
	double chance=0; // sum of the log-probabilities of the picks, for the entropy term
};

/** What the flight plan says about one lane of one leg. */
struct Lane { double y=0, ground=0, width=0, mast=0; }; // mast: top over the ground, 0 without one

struct Agent
{
	int role=-1, previous=-1, level=-1;
	bool camera=true, taken[Lanes]{};
	double battery=1, lens=.7, quality[Lanes]{};
	double startY=0, goalY=0, hold=Transit; // hold: height over the ground
	View view(int option,const Vec& pos,const std::array<Lane,Lanes>& plan) const
	{
		const int j=option/Heights;
		const auto& l=plan[j];
		const double up=Above[option%Heights];
		// All around zero and about one wide, the differences between two cameras vanish in the raw values.
		return {std::abs(pos.y-l.y)/60-2,(quality[j]-.78)/.13,double(previous==j),(battery-.86)/.08,(lens-.7)/.1,(up-85)/35,(l.width-36)/9,
			l.mast>0 ? std::clamp((l.mast-up)/20,-2.,2.) : -2.,(l.ground+up-pos.z)/50,std::abs(l.y)/60-1};
	}
	/** The designer's estimate of what an option is worth. Baselines and tests use it, the network never sees it. */
	double estimate(int option,const std::array<Lane,Lanes>& plan,double margin=1,double over=2*Radius) const
	{
		const int j=option/Heights;
		const double up=Above[option%Heights], swath=up*lens;
		if (plan[j].mast>0 && up<plan[j].mast+over) { return -1; }
		// Same weights as the mission: a point missed costs more than a blurred one.
		return std::min(1.,swath/(margin*plan[j].width))*(5+2*quality[j]*sharpness(swath))/7;
	}
};

/** Picks a lane and a height and names a bid from what one drone knows itself. */
struct Brain
{
	enum class Kind { Network, Estimate, High } kind=Kind::Network;
	Net w{};
	double margin=1; // how much wider than the lane the rule wants its swath, slopes and drift eat some of it
	double over=2*Radius; // m it wants between its height and the top of a mast
	/** Tuned on the validation courses by Tests/TrainTerrain.cpp. */
	static Brain rule() { return {Kind::Estimate,{},1.1,16}; }
	double value(const Agent& a,int option,const Vec& pos,const std::array<Lane,Lanes>& plan) const
	{
		if (kind==Kind::Network) { return score(w,a.view(option,pos,plan)); }
		if (kind==Kind::High && option%Heights!=Heights-1) { return -2; }
		return a.estimate(option,plan,margin,over);
	}
	Bid choose(int id,const Agent& a,const Vec& pos,const std::array<Lane,Lanes>& plan,int only,int& level,
		Explore* explore) const
	{
		double v[Options]{}, p[Options]{}, peak=-1e30, sum=0;
		int pick=-1;
		const auto open=[&](int o){ return only>=0 ? o/Heights==only : !a.taken[o/Heights]; };
		for (int o=0;o<Options;++o) if (open(o))
		{
			v[o]=value(a,o,pos,plan);
			if (v[o]>peak) { peak=v[o]; pick=o; }
		}
		if (pick<0) { return {}; }
		double bid=v[pick];
		if (explore)
		{
			for (int o=0;o<Options;++o) if (open(o)) { sum+=p[o]=std::exp(v[o]-peak); }
			pick=std::discrete_distribution<int>(p,p+Options)(explore->rng);
			// Nobody listens to a drone that only sets its own height.
			const double noise=only<0 ? std::normal_distribution<double>()(explore->rng) : 0;
			bid=v[pick]+Spread*noise;
			explore->chance+=std::log(p[pick]/sum);
			for (int o=0;o<Options;++o) if (open(o))
			{
				score(w,a.view(o,pos,plan),(o==pick)-p[o]/sum+(o==pick)*noise/Spread,&explore->grad);
			}
		}
		level=pick%Heights;
		return {id,pick/Heights,bid};
	}
};

struct Marker { double y=0, ground=0, quality=0; };

struct Mission
{
	std::array<Agent,Count> agents{};
	std::array<std::array<Lane,Lanes>,Legs> plan{};
	std::array<Marker,Total> markers{};
	std::array<Vec,Count> home{};
	std::array<double,2> tops{}; // m over the sea, of the course's two masts
	int failed=-1, lostLane=-1, replacement=-1, failureLane=0, forcedFailure=-1;
	int observed=0, duplicates=0, returned=0, sent=0, leg=0;
	double effort=0, data=0, homeError=0, minCharge=1, ground=1e6;
	bool blackout(int tick) const { return tick>=23*Hz && tick<35*Hz; }
	bool done(const Course& c) const { return c.tick>=team::Finish; }
	bool safe(const Course& c) const { return c.stats.gap>2*Radius && c.stats.clear>0 && ground>0 && minCharge>0; }
	bool success(const Course& c) const { return done(c) && returned==Count && observed>=Total*.95 && safe(c); }
	/** What the team pays up to now. The part of a leg is the difference between two calls. */
	double cost(const Course& c) const
	{
		const double clear=std::min(c.stats.clear,ground);
		return 5*(1.-observed/double(Total))+2*(1.-data/Total)+duplicates*.02+effort*.15+
			std::max(0.,12-clear)*.1+std::max(0.,40-c.stats.gap)*.05+(clear<=0 ? 3 : 0);
	}
	/** Height of the land over the sea. Flat along each lane, smooth slopes between lanes and legs. */
	double terrain(const Course& c,double x,double y) const
	{
		const double t=x/c.speed;
		if (t<=0 || t>=36+Slope) { return 0; }
		const auto across=[&](int k)
		{
			if (k<0 || k>=Legs) { return 0.; }
			const auto& p=plan[k];
			if (y<=p[0].y) { return p[0].ground*smooth((y-p[0].y+190)/140); }
			if (y>=p[2].y) { return p[2].ground*smooth((p[2].y+190-y)/140); }
			const int j=y<p[1].y ? 0 : 1;
			const double s=(y-p[j].y)/(p[j+1].y-p[j].y);
			return p[j].ground+(p[j+1].ground-p[j].ground)*smooth((s-.25)*2);
		};
		const int k=std::min(int(t/12),Legs);
		const double from=across(k-1), to=across(k);
		return from+(to-from)*smooth((t-12*k)/Slope);
	}
	void reset(Course& c,unsigned seed,bool hard)
	{
		*this=Mission{};
		std::mt19937 rng(seed^0x5e7au);
		std::uniform_real_distribution<double> u(-1,1);
		failureLane=int(rng()%Lanes);
		for (auto& strip:plan)
			for (int j=0;j<Lanes;++j)
			{
				strip[j]={(j-1)*120+u(rng)*(hard?18:9),(hard?40:32)*(1+u(rng)),36+u(rng)*(hard?16:13),0};
			}
		// Two of the three legs have a mast in one lane. It has a top, so it can be crossed.
		const int calm=int(rng()%Legs);
		for (int j=0,k=0;k<Legs;++k) if (k!=calm)
		{
			auto& l=plan[k][rng()%Lanes];
			l.mast=62+u(rng)*(hard?34:26);
			tops[j]=l.ground+l.mast;
			c.towers[j++]={{(9.5+12*k)*c.speed,l.y+u(rng)*8,0},hard?12.:10.};
		}
		for (int k=0;k<Legs;++k) for (int j=0;j<Lanes;++j)
		{
			std::array<int,Markers> order{};
			for (int n=0;n<Markers;++n) { order[n]=n; }
			for (int n=Markers-1;n>0;--n) { std::swap(order[n],order[rng()%(n+1)]); }
			for (int n=0;n<Markers;++n)
			{
				auto& m=markers[(k*Lanes+j)*Markers+n];
				m.y=plan[k][j].y+plan[k][j].width*(2*order[n]/double(Markers-1)-1);
				m.ground=terrain(c,c.speed*station(k,n),m.y);
			}
		}
		for (int i=0;i<Count;++i)
		{
			auto& a=agents[i];
			a.battery=.86+.13*u(rng);
			a.lens=.7+.18*u(rng);
			for (auto& q:a.quality) { q=.78+.22*u(rng); }
			a.startY=a.goalY=(i-1.5)*65;
			auto& p=c.craft[i];
			home[i]={(1.5-i)*70,a.goalY,Transit};
			p.slot=home[i];
			p.pos=home[i]+Vec{u(rng)*10,u(rng)*12,u(rng)*8}*(hard?1.6:1.);
		}
	}
	static double station(int k,int n) { return 12*k+8.5+.23*n; } // s
	void negotiate(const Course& c,const Brain& brain,Protocol protocol,Explore* explore)
	{
		const bool keep=leg>0 && (protocol==Protocol::Frozen || blackout(c.tick));
		for (auto& a:agents)
		{
			a.previous=a.role;
			a.startY=a.goalY;
			if (!keep)
			{
				a.role=-1;
				for (bool& claimed:a.taken) { claimed=false; }
			}
		}
		for (int round=0;!keep && round<Lanes;++round)
		{
			std::array<Bid,Count> bids;
			for (int i=0;i<Count;++i)
				if (agents[i].camera && agents[i].role<0)
					bids[i]=brain.choose(i,agents[i],c.craft[i].pos,plan[leg],-1,agents[i].level,explore);
			for (int i=0;i<Count;++i)
			{
				std::array<Bid,Count> inbox{};
				for (int j=0;j<Count;++j)
					if (i==j || (protocol!=Protocol::Silent && length(c.craft[i].pos-c.craft[j].pos)<=team::LinkRange))
					{
						inbox[j]=bids[j];
						sent+=i!=j && bids[j].lane>=0;
					}
				hear(agents[i],i,inbox);
			}
		}
		for (int i=0;i<Count;++i)
		{
			auto& a=agents[i];
			const bool working=a.role>=0 && a.camera;
			// Without the radio the lane stays, the height is still the drone's own business.
			if (keep && working) { brain.choose(i,a,c.craft[i].pos,plan[leg],a.role,a.level,explore); }
			a.goalY=working ? plan[leg][a.role].y : 0.;
			a.hold=working ? Above[a.level] : Transit;
			if (leg==1 && a.camera && a.role==lostLane) { replacement=i; }
		}
	}
	static void hear(Agent& a,int id,const std::array<Bid,Count>& inbox)
	{
		for (int lane=0;lane<Lanes;++lane)
		{
			Bid best;
			for (const auto& b:inbox)
				if (b.lane==lane && (best.id<0 || b.priority>best.priority)) { best=b; } // the lower number wins a tie
			if (best.id<0) { continue; }
			a.taken[lane]=true;
			if (best.id==id) { a.role=lane; }
		}
	}
	void scan(int i,const Vec& prev,const Vec& now,double speed)
	{
		const auto& a=agents[i];
		if (leg>=Legs || !a.camera || a.role<0 || prev.x>=now.x) { return; }
		for (int n=0;n<Markers;++n)
		{
			const double x=speed*station(leg,n);
			if (prev.x>=x || now.x<x) { continue; }
			auto& m=markers[(leg*Lanes+a.role)*Markers+n];
			const Vec at=prev+(now-prev)*((x-prev.x)/(now.x-prev.x));
			const double swath=(at.z-m.ground)*a.lens;
			if (std::abs(at.y-m.y)>swath) { continue; }
			if (m.quality==0) { ++observed; } else { ++duplicates; }
			const double q=std::max(m.quality,a.quality[a.role]*sharpness(swath));
			data+=q-m.quality;
			m.quality=q;
		}
	}
	/** Distance from a drone to a mast that ends at its top. */
	static double clearance(const Vec& p,const Obstacle& mast,double top)
	{
		const double out=std::hypot(p.x-mast.pos.x,p.y-mast.pos.y)-mast.radius, over=p.z-top;
		return (out>0 && over>0 ? std::hypot(out,over) : std::max(out,over))-Radius;
	}
	void advance(Course& c,const Brain& brain,Protocol protocol=Protocol::LocalBids,Explore* explore=nullptr)
	{
		if (done(c)) { return; }
		if (c.tick%(12*Hz)==0 && c.tick<=36*Hz)
		{
			leg=c.tick/(12*Hz);
			if (leg==1)
			{
				failed=0;
				for (int i=Count-1;i>=0;--i) if (agents[i].role==failureLane) { failed=i; }
				if (forcedFailure>=0) { failed=forcedFailure; }
				lostLane=agents[failed].role;
				agents[failed].camera=false;
			}
			if (leg<Legs) { negotiate(c,brain,protocol,explore); }
			else for (int i=0;i<Count;++i)
			{
				auto& a=agents[i];
				a.startY=a.goalY; a.goalY=home[i].y;
				a.hold=Transit;
			}
		}
		++c.tick;
		const Vec previous=c.forward;
		c.centre=team::Mission::route(c.time(),c.speed,c.forward);
		c.right={-c.forward.y,c.forward.x,0};
		const double blend=smooth((c.time()-12*leg)/6);
		c.error=0;
		for (int i=0;i<Count;++i)
		{
			auto& p=c.craft[i];
			auto& a=agents[i];
			const Vec oldSlot=p.slot;
			p.slot=c.centre+c.forward*home[i].x+c.right*(a.startY+(a.goalY-a.startY)*blend);
			// The height answers to the land ahead. Following the slope underfoot throws the drone off every ridge.
			const double then=smooth((c.time()+Ahead-12*leg)/6);
			const Vec next=p.slot+c.forward*(c.speed*Ahead)+c.right*((a.goalY-a.startY)*(then-blend));
			p.slot.z=std::max(terrain(c,p.slot.x,p.slot.y),terrain(c,next.x,next.y))+a.hold;
			Vec feed=(p.slot-oldSlot)*Hz;
			feed.z=0;
			const Vec error=oldSlot-p.pos;
			const auto limit=[](double v){ return std::clamp(v*.65,-42.,42.); };
			p.desired=feed+previous*limit(dot(error,previous))+c.right*limit(dot(error,c.right))+Vec{0,0,approach(p.slot.z-p.pos.z)};
			// Down by pushing, at about 0.7 g. The pilot rolls onto its back for anything steeper and comes out too low.
			p.desired.z=std::max(p.desired.z,p.velocity.z-Sink);
			const Vec before=p.pos, v=p.velocity;
			flight::flyDrone(p.velocity,p.attitude,p.desired,Dt,true,1,c.pilot);
			p.pos=p.pos+p.velocity*Dt;
			scan(i,before,p.pos,c.speed);
			// 100 m of climb costs about half a leg of cruise.
			const double work=Dt*(.002+.00003*length(p.velocity-v)*Hz+.00012*std::max(0.,p.velocity.z)+
				(leg<Legs && a.role>=0 && a.camera ? .001 : 0));
			a.battery-=work;
			minCharge=std::min(minCharge,a.battery);
			effort+=work;
			c.error+=length(p.pos-p.slot)/Count;
			ground=std::min(ground,p.pos.z-terrain(c,p.pos.x,p.pos.y)-Radius);
			for (int j=0;j<i;++j) { c.stats.gap=std::min(c.stats.gap,length(p.pos-c.craft[j].pos)); }
			for (int j=0;j<2;++j) { c.stats.clear=std::min(c.stats.clear,clearance(p.pos,c.towers[j],tops[j])); }
			if (done(c))
			{
				const double miss=length(p.pos-home[i]);
				homeError=std::max(homeError,miss);
				returned+=miss<35;
			}
		}
	}
};
}
