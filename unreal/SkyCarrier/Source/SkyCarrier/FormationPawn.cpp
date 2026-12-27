#include "FormationPawn.h"
#include "FormationPolicy.h"
#include "SurveyTeamPolicy.h"
#include "SurveyTerrainPolicy.h"
#include "Camera/CameraComponent.h"
#include "Components/DynamicMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DynamicMesh/DynamicMesh3.h"
#include "DynamicMesh/MeshNormals.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

AFormationPawn::AFormationPawn()
{
	PrimaryActorTick.bCanEverTick = true;
	auto* View = CreateDefaultSubobject<UCameraComponent>(TEXT("CourseCamera"));
	RootComponent = View;
	View->SetFieldOfView(74);
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Body(TEXT("/Game/Models/Drone"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Left(TEXT("/Game/Models/DroneWingL"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Right(TEXT("/Game/Models/DroneWingR"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Pillar(TEXT("/Engine/BasicShapes/Cylinder"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Paint(TEXT("/Game/Materials/MI_Dark"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Band(TEXT("/Game/Materials/MI_Yellow"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Cap(TEXT("/Game/Materials/MI_Light"));
	const auto Make = [this](FName Name, UStaticMesh* Mesh, USceneComponent* Parent)
	{
		auto* Part = CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Part->SetStaticMesh(Mesh);
		Part->SetupAttachment(Parent);
		Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		if (Parent == RootComponent) { Part->SetAbsolute(true,true,true); }
		return Part;
	};
	for (int32 I=0; I<formation::Count; ++I)
	{
		auto* Hull = Make(*FString::Printf(TEXT("Plane%d"),I), Body.Object, View);
		Planes.Add(Hull);
		Hull->SetWorldScale3D(FVector(2));
		Make(*FString::Printf(TEXT("Left%d"),I), Left.Object, Hull)->SetRelativeLocation({0,-367.5,10.5});
		Make(*FString::Printf(TEXT("Right%d"),I), Right.Object, Hull)->SetRelativeLocation({0,367.5,10.5});
	}
	for (int32 I=0; I<2; ++I)
	{
		auto* Tower = Make(*FString::Printf(TEXT("Obstacle%d"),I), Pillar.Object, View);
		Tower->SetMaterial(0,Paint.Object);
		for (int32 J=0; J<5; ++J)
		{
			auto* Stripe = Make(*FString::Printf(TEXT("Stripe%d_%d"),I,J), Pillar.Object, Tower);
			Stripe->SetRelativeLocation(FVector(0,0,49.1-J*4.5));
			Stripe->SetRelativeScale3D(FVector(1.006,1.006,J ? .019 : .0195));
			Stripe->SetMaterial(0,J % 2 ? Cap.Object : Band.Object);
		}
		Towers.Add(Tower);
	}
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Soil(TEXT("/Game/Materials/M_Land"));
	Land = CreateDefaultSubobject<UDynamicMeshComponent>(TEXT("Land"));
	Land->SetupAttachment(View);
	Land->SetAbsolute(true,true,true);
	Land->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Land->SetMaterial(0,Soil.Object);
}

/** The relief the drones measure, from the same function the flight uses. */
void AFormationPawn::Raise()
{
	constexpr int32 Rows = 380, Columns = 41;
	const double Length = Course.speed*(36+formation::terrain::Slope);
	UE::Geometry::FDynamicMesh3 Mesh;
	for (int32 I=0; I<Rows; ++I) for (int32 J=0; J<Columns; ++J)
	{
		const double X = Length*I/(Rows-1), Y = -350+700.*J/(Columns-1);
		Mesh.AppendVertex(FVector3d(WorldPoint({X,Y,Terrain.terrain(Course,X,Y)})));
	}
	for (int32 I=0; I+1<Rows; ++I) for (int32 J=0; J+1<Columns; ++J)
	{
		const int32 A = I*Columns+J, B = A+Columns;
		Mesh.AppendTriangle(A,A+1,B+1);
		Mesh.AppendTriangle(A,B+1,B);
	}
	Mesh.EnableAttributes();
	UE::Geometry::FMeshNormals::InitializeOverlayToPerVertexNormals(Mesh.Attributes()->PrimaryNormals(),false);
	Land->SetMesh(MoveTemp(Mesh));
}

FVector AFormationPawn::WorldPoint(const flight::Vec& P) const
{
	return FVector(P.x,P.y,P.z+(bTerrain ? -2 : 800))*100; // flat land lies just under the sea
}

void AFormationPawn::BeginPlay()
{
	Super::BeginPlay();
	bTerrain = FParse::Param(FCommandLine::Get(),TEXT("SurveyTerrain"));
	bTeam = !bTerrain && FParse::Param(FCommandLine::Get(),TEXT("SurveyTeam"));
	bChoice = !bTerrain && !bTeam && FParse::Param(FCommandLine::Get(),TEXT("FormationChoice"));
	if (bTeam || bTerrain) { Seed = 160000; }
	if (bChoice) { Seed = 90000; }
	FParse::Value(FCommandLine::Get(),TEXT("FormationSeed="),Seed);
	bStress = FParse::Param(FCommandLine::Get(),TEXT("FormationStress"));
	if (FParse::Param(FCommandLine::Get(),TEXT("FormationOutage"))) { ModeIndex = 4; }
	Restart();
}

formation::Mode AFormationPawn::ObservationMode() const
{
	using formation::Mode;
	constexpr Mode Modes[] = {Mode::Shared,Mode::Solo,Mode::NoBroadcast,Mode::Solo,
		Mode::Outage,Mode::Outage,Mode::Shared,Mode::NoBroadcast,Mode::Solo};
	return Modes[ModeIndex];
}

void AFormationPawn::Restart()
{
	Course = formation::Course(Seed,bStress);
	Motion = {};
	Course.pilot.audit = &Motion;
	if (bTeam)
	{
		Team.reset(Course,Seed,bStress);
		if (ProtocolIndex==2)
		{
			// During a comparison disable precisely the sensor lost in the connected run.
			auto Baseline = Team;
			Baseline.negotiate(Course,formation::team::trainedActor,formation::team::Protocol::LocalBids,nullptr,nullptr);
			for (int I=0;I<formation::Count;++I)
				if (Baseline.agents[I].role==Baseline.failureLane) { Team.forcedFailure=I; break; }
		}
	}
	if (bChoice) { Survey.reset(Course,Seed,bStress); }
	if (bTerrain) { Terrain.reset(Course,Seed,bStress); Raise(); }
	Accumulator = 0;
	bFrozen = false;
	for (int32 I=0; I<Towers.Num(); ++I)
	{
		Towers[I]->SetVisibility(!bChoice,true);
		if (bChoice) { continue; }
		const auto& O = Course.towers[I];
		if (bTerrain)
		{
			const double Top = Terrain.tops[I];
			Towers[I]->SetWorldLocation(WorldPoint({O.pos.x,O.pos.y,Top/2}));
			Towers[I]->SetWorldScale3D(FVector(2*O.radius,2*O.radius,Top));
			continue;
		}
		Towers[I]->SetWorldLocation(WorldPoint(O.pos)-FVector(0,0,38000));
		Towers[I]->SetWorldScale3D(FVector(2*O.radius,2*O.radius,840));
	}
	Refresh();
}

void AFormationPawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (auto* PC = Cast<APlayerController>(GetController()))
	{
		if (PC->WasInputKeyJustPressed(EKeys::SpaceBar)) { bFrozen = !bFrozen; }
		if (PC->WasInputKeyJustPressed(EKeys::R)) { Restart(); }
		if (PC->WasInputKeyJustPressed(EKeys::N)) { ++Seed; Restart(); }
		if (PC->WasInputKeyJustPressed(EKeys::H)) { bStress = !bStress; Restart(); }
		const FKey Keys[] = {EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four,EKeys::Five,EKeys::Six,EKeys::Seven,EKeys::Eight,EKeys::Nine};
		for (int32 I=0; I<UE_ARRAY_COUNT(Keys); ++I)
		{
			if (!PC->WasInputKeyJustPressed(Keys[I])) { continue; }
			if (bTerrain && I<3) { Pilot=I; Restart(); }
			else if (bTeam && I<3) { ProtocolIndex=I; Restart(); }
			else if (bChoice && I<3) { Selector=I; Restart(); }
			else if (!bTerrain && !bTeam && !bChoice) { ModeIndex=I; Restart(); }
		}
	}
	if (bFrozen || Finished()) { return; }
	const auto Mode = ObservationMode();
	const auto& Weights = formation::trained((ModeIndex == 4 || ModeIndex >= 6) ? formation::Mode::Outage :
		ModeIndex == 1 ? formation::Mode::Solo : formation::Mode::Shared);
	Accumulator += FMath::Min(double(DeltaSeconds),.25);
	using formation::terrain::Brain;
	static const Brain Pilots[] = {{Brain::Kind::Network,formation::terrain::trainedNet},Brain::rule(),{Brain::Kind::High}};
	while (Accumulator >= formation::Dt && !Finished())
	{
		if (bTerrain) { Terrain.advance(Course,Pilots[Pilot]); }
		else if (bTeam)
		{
			Team.advance(Course,formation::team::trainedActor,static_cast<formation::team::Protocol>(ProtocolIndex));
		}
		else if (bChoice)
		{
			if (Survey.ready(Course))
			{
				static constexpr formation::survey::Weights RandomStart = {
#include "../../Tests/policies/choice/B.txt"
				};
				static constexpr formation::survey::Weights Imitation = {
#include "../../Tests/policies/choice/C.txt"
				};
				const auto Options = Survey.options(Course);
				const auto* Net = Selector==0 ? nullptr : Selector==1 ? &RandomStart : &Imitation;
				Survey.accept(Course,Options[Survey.choose(Options,Net)]);
			}
			Survey.advance(Course);
		}
		else { Course.step(Weights, Mode); }
		Accumulator -= formation::Dt;
	}
	Refresh();
	if (bTerrain && Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("SURVEY_TERRAIN seed %u pilot %d pass %d measured %d quality %.4f returned %d clearance %.2f ground %.2f"),
			Seed,Pilot,Terrain.success(Course),Terrain.observed,Terrain.data/formation::team::Total,Terrain.returned,Course.stats.clear,Terrain.ground);
	}
	else if (bTeam && Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("SURVEY_TEAM seed %u mode %d pass %d measured %d returned %d forward %.3f reversed %lld"),
			Seed,ProtocolIndex,Team.success(Course),Team.observed,Team.returned,Motion.minForward,Motion.reversing);
	}
	else if (bChoice && Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("SURVEY seed %u model %d pass %d legs %d error %.4f gap %.4f"),
			Seed,Selector,Survey.pass(Course),Survey.valid,Survey.spanError,Course.stats.gap);
	}
	else if (Finished())
	{
		UE_LOG(LogTemp,Display,TEXT("FORMATION seed %u mode %d success %d shape %.3f clearance %.3f recovery %.3f rejoined %d rejoin %.3f"),
			Seed,ModeIndex,Course.stats.passed(Mode),Course.stats.shape,Course.stats.clear,Course.stats.recovery,Course.stats.rejoined,Course.stats.rejoin);
	}
}

void AFormationPawn::Refresh()
{
	const auto Axis = [](const flight::Vec& V){ return FVector(V.x,V.y,V.z); };
	FVector Target = FVector::ZeroVector;
	int32 Number = 0;
	for (int32 I=0; I<Planes.Num(); ++I)
	{
		const auto& C = Course.craft[I];
		Planes[I]->SetVisibility(C.active,true);
		if (!C.active) { continue; }
		const FVector Here = WorldPoint(C.pos);
		const auto Nose = Course.tick ? Axis(C.attitude.nose) : FVector::ForwardVector;
		Planes[I]->SetWorldLocationAndRotation(Here, FRotationMatrix::MakeFromXZ(Nose,Axis(C.attitude.wing)).ToQuat());
		Target += Here;
		++Number;
	}
	Target /= Number;
	// Low enough to tell the heights apart over relief, from above on the flat courses.
	const FVector Eye = Target + (bTerrain ? Axis(Course.forward)*-31000 + FVector(0,0,11500) : Axis(Course.forward)*-27500 + FVector(0,0,33000));
	SetActorLocationAndRotation(Eye,(Target-Eye).Rotation());
}
