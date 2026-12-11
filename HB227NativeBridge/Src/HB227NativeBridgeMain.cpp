/*=============================================================================
	HB227NativeBridgeMain.cpp - Unreal 227k native package wrapping HBVehicleCore.
=============================================================================*/

#include <chrono>
#include "HB227NativeBridgePrivate.h"
#include "UnTerrainInfo.h"

extern "C" {
#include "HBVehicleCore.c"
#include "HBVehicleCore3D.c"
#include "HBVehicleContact.c"
#include "HBVehicleTraction.c"
#include "HBVehicleCCD.c"
#include "HBVehicleConvex.c"
#include "HBVehicleMotion.c"
#include "HBVehicleConstraint.c"
#include "HBVehicleWheel.c"
#include "HBVehicleVolume.c"
#include "HBVehicleArticulation.c"
#include "HBVehicleUnified.c"
#include "HBVehicleBVH.c"
}

IMPLEMENT_PACKAGE(HB227NativeBridge);
IMPLEMENT_CLASS(AHBVehicleBridge);
IMPLEMENT_CLASS(AHBVehicleBridge3D);

#define NAMES_ONLY
#define AUTOGENERATE_NAME(name) FName HB227NATIVEBRIDGE_##name=FName(TEXT(#name),FNAME_Intrinsic);
#define AUTOGENERATE_FUNCTION(cls,idx,name) IMPLEMENT_FUNCTION(cls, idx, name)
#include "HB227NativeBridgeClasses.h"
#undef NAMES_ONLY
#undef AUTOGENERATE_NAME
#undef AUTOGENERATE_FUNCTION

static void ClearInput(HBV_Input& In)
{
	INT i;
	appMemzero(&In, sizeof(In));
	In.delta_seconds = 1.f / 60.f;
	for (i = 0; i < 4; ++i)
	{
		In.wheel_contact[i] = 1.f;
		In.wheel_grip[i] = 1.f;
	}
}

static FHBVRuntime* GetRuntime(AHBVehicleBridge* Self)
{
	return Self ? (FHBVRuntime*)Self->NativeRuntime : NULL;
}

static void SyncOutputs(AHBVehicleBridge* Self)
{
	FHBVRuntime* R = GetRuntime(Self);
	if (!R) return;
	Self->OutPosX_m = R->State.pos_x_m;
	Self->OutPosY_m = R->State.pos_y_m;
	Self->OutForwardX = R->State.forward_x;
	Self->OutForwardY = R->State.forward_y;
	Self->OutSpeed_mps = R->State.speed_mps;
	Self->OutLateralSpeed_mps = R->State.lateral_speed_mps;
	Self->OutYawRate_radps = R->State.yaw_rate_radps;
	Self->OutSteerRad = R->State.steering_angle_rad;
	Self->OutContacts = R->Telemetry.grounded_wheels;
	Self->OutTraction = R->Telemetry.mean_traction;
	Self->OutAccel = R->Telemetry.forward_acceleration_mps2;
	Self->OutVelX_mps = R->Telemetry.velocity_x_mps;
	Self->OutVelY_mps = R->Telemetry.velocity_y_mps;
}

void AHBVehicleBridge::Destroy()
{
	guard(AHBVehicleBridge::Destroy);
	if (NativeRuntime)
	{
		delete GetRuntime(this);
		NativeRuntime = NULL;
	}
	bReady = 0;
	Super::Destroy();
	unguard;
}

void AHBVehicleBridge::execNativeInit(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeInit);
	P_FINISH;

	UBOOL Ok = 0;
	if (!NativeRuntime)
	{
		FHBVRuntime* R = new FHBVRuntime();
		appMemzero(R, sizeof(*R));
		HBV_DefaultConfig(&R->Config);
		HBV_Reset(&R->State);
		ClearInput(R->Input);
		appMemzero(&R->Telemetry, sizeof(R->Telemetry));
		NativeRuntime = (BYTE*)R;
	}
	if (NativeRuntime)
	{
		bReady = 1;
		SyncOutputs(this);
		Ok = 1;
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge::execNativeReset(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeReset);
	P_FINISH;
	FHBVRuntime* R = GetRuntime(this);
	if (R)
	{
		HBV_Reset(&R->State);
		ClearInput(R->Input);
		appMemzero(&R->Telemetry, sizeof(R->Telemetry));
		SyncOutputs(this);
	}
	unguardexec;
}

void AHBVehicleBridge::execNativeSetPose(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeSetPose);
	P_GET_FLOAT(PosX);
	P_GET_FLOAT(PosY);
	P_GET_FLOAT(FwdX);
	P_GET_FLOAT(FwdY);
	P_FINISH;

	FHBVRuntime* R = GetRuntime(this);
	if (!R) return;
	HBV_Reset(&R->State);
	R->State.pos_x_m = PosX;
	R->State.pos_y_m = PosY;
	{
		FLOAT n = appSqrt(FwdX * FwdX + FwdY * FwdY);
		if (n > 0.0001f)
		{
			R->State.forward_x = FwdX / n;
			R->State.forward_y = FwdY / n;
		}
		else
		{
			R->State.forward_x = 1.f;
			R->State.forward_y = 0.f;
		}
	}
	SyncOutputs(this);
	unguardexec;
}

void AHBVehicleBridge::execNativeSetControls(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeSetControls);
	P_GET_FLOAT(Throttle);
	P_GET_FLOAT(Steering);
	P_GET_FLOAT(Brake);
	P_GET_FLOAT(Handbrake);
	P_FINISH;

	FHBVRuntime* R = GetRuntime(this);
	if (!R) return;
	R->Input.throttle = Throttle;
	R->Input.steering = Steering;
	R->Input.brake = Brake;
	R->Input.handbrake = Handbrake;
	unguardexec;
}

void AHBVehicleBridge::execNativeSetWheelContact(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeSetWheelContact);
	P_GET_INT(WheelIndex);
	P_GET_FLOAT(Contact);
	P_GET_FLOAT(Grip);
	P_FINISH;

	FHBVRuntime* R = GetRuntime(this);
	if (!R) return;
	if (WheelIndex < 0 || WheelIndex >= 4) return;
	R->Input.wheel_contact[WheelIndex] = Contact;
	R->Input.wheel_grip[WheelIndex] = Grip;
	unguardexec;
}

void AHBVehicleBridge::execNativeStep(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge::execNativeStep);
	P_GET_FLOAT(DeltaSeconds);
	P_FINISH;

	UBOOL Ok = 0;
	FHBVRuntime* R = GetRuntime(this);
	if (R && bReady)
	{
		R->Input.delta_seconds = DeltaSeconds;
		if (HBV_Step(&R->Config, &R->Input, &R->State, &R->Telemetry))
		{
			SyncOutputs(this);
			Ok = 1;
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

/* ----------------------------- HBVehicleBridge3D ----------------------------- */

static FHBV3Runtime* GetRuntime3D(AHBVehicleBridge3D* Self)
{
	return Self ? (FHBV3Runtime*)Self->NativeRuntime : NULL;
}

static double V15Now()
{
 typedef std::chrono::steady_clock Clock;
 static const Clock::time_point Epoch=Clock::now();
 return std::chrono::duration<double>(Clock::now()-Epoch).count();
}
struct FV15Scope {
 FHBV3Runtime* R; INT Kind; double Start;
 FV15Scope(FHBV3Runtime* Runtime,INT K):R(Runtime),Kind(K),Start(0) {
  if(R && R->V15Enabled) Start=V15Now(); else R=NULL;
 }
 ~FV15Scope() { if(R){R->V15Calls[Kind]++;R->V15Seconds[Kind]+=V15Now()-Start;} }
};
void AHBVehicleBridge3D::execV15Clock(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV15Clock);
 P_FINISH; *(FLOAT*)Result=(FLOAT)V15Now();
 unguardexec;
}
void AHBVehicleBridge3D::execV15ProfileEnable(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV15ProfileEnable);
 P_GET_UBOOL(Enable); P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);
 if(R){R->V15Enabled=Enable;appMemzero(R->V15Calls,sizeof(R->V15Calls));appMemzero(R->V15Seconds,sizeof(R->V15Seconds));}
 unguardexec;
}
void AHBVehicleBridge3D::execV15NativeStats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV15NativeStats);
 P_GET_INT(Kind); P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);
 *(FVector*)Result=(R&&Kind>=0&&Kind<3)?FVector((FLOAT)R->V15Calls[Kind],(FLOAT)(1000.0*R->V15Seconds[Kind]),0):FVector(0,0,0);
 unguardexec;
}
static void V151FillKey(FV151TraceKey& K,const FVector& A,const FVector& B,const FVector& E,INT Flags,UBOOL Actors)
{
 // Exact float bit patterns; no rounding or approximate spatial matches.
 FLOAT V[9]={A.X,A.Y,A.Z,B.X,B.Y,B.Z,E.X,E.Y,E.Z};
 appMemcpy(K.Bits,V,sizeof(V));
 K.Bits[9]=(DWORD)Flags; K.Bits[10]=Actors?1:0;
}
static DWORD V151Hash(const FV151TraceKey& K)
{
 DWORD H=2166136261u;
 for(INT I=0;I<11;I++){H^=K.Bits[I];H*=16777619u;H^=H>>13;}
 return H;
}
static UBOOL V151Equal(const FV151TraceKey& A,const FV151TraceKey& B)
{
 for(INT I=0;I<11;I++)if(A.Bits[I]!=B.Bits[I])return 0;
 return 1;
}
static UBOOL V151VectorEqual(const FVector& A,const FVector& B)
{
 return A.X==B.X && A.Y==B.Y && A.Z==B.Z;
}
void AHBVehicleBridge3D::execV151BeginStep(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV151BeginStep);
 P_FINISH; FHBV3Runtime* R=GetRuntime3D(this);
 if(R && ++R->V151Epoch==0){appMemzero(R->V151Entries,sizeof(R->V151Entries));R->V151Epoch=1;}
 unguardexec;
}
void AHBVehicleBridge3D::execV151Observe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV151Observe);
 P_GET_VECTOR(A);P_GET_VECTOR(B);P_GET_VECTOR(E);P_GET_INT(Flags);P_GET_UBOOL(Actors);P_GET_INT(Kind);P_GET_INT(Phase);
 P_GET_OBJECT(AActor,Hit);P_GET_VECTOR(Loc);P_GET_VECTOR(Norm);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);
 if(R&&R->V151Epoch&&Phase>0&&Kind>=0&&Kind<5){
  FV151TraceStats& S=R->V151;S.Queries++;S.ByKind[Kind]++;
  FV151TraceKey K;V151FillKey(K,A,B,E,Flags,Actors);
  DWORD Slot=V151Hash(K)&511u;UBOOL Found=0;
  for(INT I=0;I<512;I++){
   FV151TraceEntry& X=R->V151Entries[(Slot+I)&511u];
   if(X.Epoch!=R->V151Epoch){
    X.Key=K;X.Epoch=R->V151Epoch;X.Phase=Phase;X.Hit=Hit;X.Loc=Loc;X.Normal=Norm;Found=1;break;
   }
   if(!V151Equal(K,X.Key))continue;
   S.Repeats++;S.RepeatKind[Kind]++;
   UBOOL SamePhase=(X.Phase==Phase);
   UBOOL Same=(X.Hit==Hit && V151VectorEqual(X.Loc,Loc) && V151VectorEqual(X.Normal,Norm));
   if(SamePhase){S.SamePhase++;if(Same){S.PhaseSameKind[Kind]++;if(!Hit)S.MissSame++;else if(Hit->IsA(ALevelInfo::StaticClass()))S.WorldSame++;else S.OtherSame++;}}
   if(Same)S.SameResult++;else S.Changed++;
   X.Phase=Phase;X.Hit=Hit;X.Loc=Loc;X.Normal=Norm;Found=1;break;
  }
  if(!Found)S.Overflow++;
 }
 unguardexec;
}
void AHBVehicleBridge3D::execV151Stats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV151Stats);
 P_GET_INT(Kind);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);FVector V(0,0,0);
 if(R){const FV151TraceStats& S=R->V151;
  if(Kind==0)V=FVector(S.Queries,S.Repeats,S.SamePhase);
  else if(Kind==1)V=FVector(S.SameResult,S.Changed,S.Overflow);
  else if(Kind==2)V=FVector(S.WorldSame,S.MissSame,S.OtherSame);
  else if(Kind>=3&&Kind<8){INT I=Kind-3;V=FVector(S.ByKind[I],S.RepeatKind[I],S.PhaseSameKind[I]);}
 }
 *(FVector*)Result=V;
 unguardexec;
}
void AHBVehicleBridge3D::execV152WheelRays(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV152WheelRays);
 P_GET_OBJECT(AActor,Context);P_GET_VECTOR(Attach);P_GET_VECTOR(RayDelta);P_GET_VECTOR(LongDir);P_GET_VECTOR(Axle);P_GET_VECTOR(GroundMove);P_GET_FLOAT(Radius);P_GET_INT(Count);
 P_GET_ARRAY_REF(TArray<AActor*>,Hits);P_GET_ARRAY_REF(TArray<FVector>,Points);P_GET_ARRAY_REF(TArray<FVector>,Normals);P_FINISH;
 *(UBOOL*)Result=0;
 FHBV3Runtime* R=GetRuntime3D(this);
 ULevel* L=Context?Context->GetLevel():NULL;
 if(!R||!L||!Hits||!Points||!Normals||Count<7||Count>9)return;
 if(Hits->Num()!=9)Hits->SetSize(9);if(Points->Num()!=9)Points->SetSize(9);if(Normals->Num()!=9)Normals->SetSize(9);
 R->V152Batches++;
 const DWORD Flags=TRACE_Movers|TRACE_Level|TRACE_Others|TRACE_Blocking|TRACE_Volumes;
 for(INT I=0;I<9;I++){
  (*Hits)(I)=NULL;(*Points)(I)=FVector(0,0,0);(*Normals)(I)=FVector(0,0,0);
  if(I>=Count)continue;
  FVector Offset(0,0,0);
  switch(I){
   case 1:Offset=LongDir*(Radius*0.55f);break;
   case 2:Offset=LongDir*(Radius*-0.55f);break;
   case 3:Offset=Axle*(Radius*0.30f);break;
   case 4:Offset=Axle*(Radius*-0.30f);break;
   case 5:Offset=LongDir*(Radius*0.65f);break;
   case 6:Offset=LongDir*(Radius*-0.65f);break;
   case 7:Offset=GroundMove*(Radius*0.55f);break;
   case 8:Offset=GroundMove*(Radius*-0.55f);break;
  }
  const FVector Start=Attach+Offset,End=Start+RayDelta;
  FCheckResult Hit(1.f);R->V152Rays++;
  L->SingleLineCheck(Hit,Context,End,Start,Flags,FVector(0,0,0),0);
  if(Hit.Actor){(*Hits)(I)=Hit.Actor;(*Points)(I)=Hit.Location;(*Normals)(I)=Hit.Normal;R->V152Hits++;}
 }
 *(UBOOL*)Result=1;
 unguardexec;
}
void AHBVehicleBridge3D::execV152Stats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV152Stats);
 P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);
 *(FVector*)Result=R?FVector(R->V152Batches,R->V152Rays,R->V152Hits):FVector(0,0,0);
 unguardexec;
}
static void SyncOutputs3D(AHBVehicleBridge3D* Self)
{
	FHBV3Runtime* R = GetRuntime3D(Self);
	FLOAT Yaw = 0.f, Pitch = 0.f, Roll = 0.f;
	if (!R) return;
	HBV3_GetOrientationEuler(&R->State, &Yaw, &Pitch, &Roll);
	Self->OutPosX_m = R->State.pos_x_m;
	Self->OutPosY_m = R->State.pos_y_m;
	Self->OutPosZ_m = R->State.pos_z_m;
	Self->OutVelX_mps = R->State.vel_x_mps;
	Self->OutVelY_mps = R->State.vel_y_mps;
	Self->OutVelZ_mps = R->State.vel_z_mps;
	Self->OutYaw_rad = Yaw;
	Self->OutPitch_rad = Pitch;
	Self->OutRoll_rad = Roll;
	Self->OutQuatW = R->State.quat_w;
	Self->OutQuatX = R->State.quat_x;
	Self->OutQuatY = R->State.quat_y;
	Self->OutQuatZ = R->State.quat_z;
	Self->OutAngX_radps = R->State.ang_x_radps;
	Self->OutAngY_radps = R->State.ang_y_radps;
	Self->OutAngZ_radps = R->State.ang_z_radps;
	Self->OutSpeed_mps = R->Telemetry.speed_mps;
	Self->OutContacts = R->Telemetry.contact_count;
	Self->OutUniqueContacts = R->Telemetry.unique_contact_count;
	Self->OutSolverIterations = R->Telemetry.solver_iterations;
	Self->OutAngularSpeed_radps = R->Telemetry.angular_speed_radps;
	Self->OutMaxPen_m = R->Telemetry.max_penetration_m;
	Self->OutOverload = R->Telemetry.overload_substeps;
	Self->OutAPIVersion = (FLOAT)HBV3_GetAPIVersion();
	Self->OutWheel0Length_m = R->SuspensionOutputs[0].length_m;
	Self->OutWheel0Compression_m = R->SuspensionOutputs[0].compression_m;
	Self->OutWheel0Spring_N = R->SuspensionOutputs[0].spring_force_n;
	Self->OutWheel0Damper_N = R->SuspensionOutputs[0].damper_force_n;
	Self->OutWheel0NormalLoad_N = R->SuspensionOutputs[0].normal_load_n;
	Self->OutWheel0Status = (FLOAT)R->SuspensionOutputs[0].status;
	Self->OutWheel1Length_m = R->SuspensionOutputs[1].length_m;
	Self->OutWheel1Compression_m = R->SuspensionOutputs[1].compression_m;
	Self->OutWheel1Spring_N = R->SuspensionOutputs[1].spring_force_n;
	Self->OutWheel1Damper_N = R->SuspensionOutputs[1].damper_force_n;
	Self->OutWheel1NormalLoad_N = R->SuspensionOutputs[1].normal_load_n;
	Self->OutWheel1Status = (FLOAT)R->SuspensionOutputs[1].status;
	Self->OutWheel2Length_m = R->SuspensionOutputs[2].length_m;
	Self->OutWheel2Compression_m = R->SuspensionOutputs[2].compression_m;
	Self->OutWheel2Spring_N = R->SuspensionOutputs[2].spring_force_n;
	Self->OutWheel2Damper_N = R->SuspensionOutputs[2].damper_force_n;
	Self->OutWheel2NormalLoad_N = R->SuspensionOutputs[2].normal_load_n;
	Self->OutWheel2Status = (FLOAT)R->SuspensionOutputs[2].status;
	Self->OutWheel3Length_m = R->SuspensionOutputs[3].length_m;
	Self->OutWheel3Compression_m = R->SuspensionOutputs[3].compression_m;
	Self->OutWheel3Spring_N = R->SuspensionOutputs[3].spring_force_n;
	Self->OutWheel3Damper_N = R->SuspensionOutputs[3].damper_force_n;
	Self->OutWheel3NormalLoad_N = R->SuspensionOutputs[3].normal_load_n;
	Self->OutWheel3Status = (FLOAT)R->SuspensionOutputs[3].status;	Self->OutWheel4Length_m = R->SuspensionOutputs[4].length_m;
	Self->OutWheel4Compression_m = R->SuspensionOutputs[4].compression_m;
	Self->OutWheel4Spring_N = R->SuspensionOutputs[4].spring_force_n;
	Self->OutWheel4Damper_N = R->SuspensionOutputs[4].damper_force_n;
	Self->OutWheel4NormalLoad_N = R->SuspensionOutputs[4].normal_load_n;
	Self->OutWheel4Status = (FLOAT)R->SuspensionOutputs[4].status;	Self->OutWheel5Length_m = R->SuspensionOutputs[5].length_m;
	Self->OutWheel5Compression_m = R->SuspensionOutputs[5].compression_m;
	Self->OutWheel5Spring_N = R->SuspensionOutputs[5].spring_force_n;
	Self->OutWheel5Damper_N = R->SuspensionOutputs[5].damper_force_n;
	Self->OutWheel5NormalLoad_N = R->SuspensionOutputs[5].normal_load_n;
	Self->OutWheel5Status = (FLOAT)R->SuspensionOutputs[5].status;
}

static void V154FreeSpatial(FHBV3Runtime* R);
void AHBVehicleBridge3D::Destroy()
{
	guard(AHBVehicleBridge3D::Destroy);
	if (NativeRuntime)
	{
		V154FreeSpatial(GetRuntime3D(this));delete GetRuntime3D(this);
		NativeRuntime = NULL;
	}
	bReady = 0;
	Super::Destroy();
	unguard;
}

void AHBVehicleBridge3D::execNativeInit(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeInit);
	P_GET_FLOAT(MassKg);
	P_GET_FLOAT(HalfX);
	P_GET_FLOAT(HalfY);
	P_GET_FLOAT(HalfZ);
	P_FINISH;

	UBOOL Ok = 0;
	OutAPIVersion = (FLOAT)HBV3_GetAPIVersion();
	bReady = 0;
	if (HBV3_GetAPIVersion() != 3u)
	{
		*(UBOOL*)Result = 0;
		return;
	}
	if (!NativeRuntime)
	{
		FHBV3Runtime* R = new FHBV3Runtime();
		appMemzero(R, sizeof(*R));
		HBV3_DefaultConfig(&R->Config);
		HBV3_Reset(&R->State);
  R->V171Ready=0;
		R->SuspensionPrepared = 0;
		R->ContactCount = 0;
		R->ContactOverflow = 0;
		appMemzero(R->SuspensionConfigs, sizeof(R->SuspensionConfigs));
		appMemzero(R->SuspensionHits, sizeof(R->SuspensionHits));
		appMemzero(R->SuspensionOutputs, sizeof(R->SuspensionOutputs));
		appMemzero(R->SuspensionConfigured, sizeof(R->SuspensionConfigured));
		NativeRuntime = (BYTE*)R;
	}
	{
		FHBV3Runtime* R = GetRuntime3D(this);
		if (R)
		{
			R->SuspensionPrepared = 0;
			if (HBV3_ConfigureBox(&R->Config, MassKg, HalfX, HalfY, HalfZ))
			{
				bReady = 1;
				SyncOutputs3D(this);
				Ok = 1;
			}
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeReset(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeReset);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R)
	{
		HBV3_Reset(&R->State);
  R->V171Ready=0;
		R->SuspensionPrepared = 0;
		R->ContactCount = 0;
		R->ContactOverflow = 0;
		appMemzero(R->SuspensionHits, sizeof(R->SuspensionHits));
		appMemzero(R->SuspensionOutputs, sizeof(R->SuspensionOutputs));
		appMemzero(&R->Telemetry, sizeof(R->Telemetry));
		SyncOutputs3D(this);
	}
	unguardexec;
}

void AHBVehicleBridge3D::execNativeSetGravity(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeSetGravity);
	P_GET_FLOAT(Gx);
	P_GET_FLOAT(Gy);
	P_GET_FLOAT(Gz);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (!R) return;
 R->V171Ready=0;
	R->Config.gravity_x = Gx;
	R->Config.gravity_y = Gy;
	R->Config.gravity_z = Gz;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeSetState(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeSetState);
	P_GET_FLOAT(Px);
	P_GET_FLOAT(Py);
	P_GET_FLOAT(Pz);
	P_GET_FLOAT(Vx);
	P_GET_FLOAT(Vy);
	P_GET_FLOAT(Vz);
	P_GET_FLOAT(Yaw);
	P_GET_FLOAT(Pitch);
	P_GET_FLOAT(Roll);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	HBV3_State Candidate;
	if (!R) return;
	Candidate = R->State;
	Candidate.pos_x_m = Px;
	Candidate.pos_y_m = Py;
	Candidate.pos_z_m = Pz;
	Candidate.vel_x_mps = Vx;
	Candidate.vel_y_mps = Vy;
	Candidate.vel_z_mps = Vz;
	if (HBV3_SetOrientationEuler(&Candidate, Yaw, Pitch, Roll) &&
		HBV3_SetStateValidated(&R->State, &Candidate))
	{
  R->V171Ready=0;
		R->SuspensionPrepared = 0;
		SyncOutputs3D(this);
	}
	unguardexec;
}

void AHBVehicleBridge3D::execNativeSetRigidState(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeSetRigidState);
	P_GET_FLOAT(Px); P_GET_FLOAT(Py); P_GET_FLOAT(Pz);
	P_GET_FLOAT(Vx); P_GET_FLOAT(Vy); P_GET_FLOAT(Vz);
	P_GET_FLOAT(Qw); P_GET_FLOAT(Qx); P_GET_FLOAT(Qy); P_GET_FLOAT(Qz);
	P_GET_FLOAT(Wx); P_GET_FLOAT(Wy); P_GET_FLOAT(Wz);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R)
	{
		HBV3_State Candidate = R->State;
		Candidate.pos_x_m = Px; Candidate.pos_y_m = Py; Candidate.pos_z_m = Pz;
		Candidate.vel_x_mps = Vx; Candidate.vel_y_mps = Vy; Candidate.vel_z_mps = Vz;
		Candidate.quat_w = Qw; Candidate.quat_x = Qx;
		Candidate.quat_y = Qy; Candidate.quat_z = Qz;
		Candidate.ang_x_radps = Wx; Candidate.ang_y_radps = Wy;
		Candidate.ang_z_radps = Wz;
		if (HBV3_SetStateValidated(&R->State, &Candidate))
		{
            appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
   R->V171Ready=0;
			R->SuspensionPrepared = 0;
			SyncOutputs3D(this);
			Ok = 1;
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeClearContacts(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeClearContacts);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (!R) return;
	R->ContactCount = 0;
	R->ContactOverflow = 0;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeAddContact(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeAddContact);
	P_GET_FLOAT(Nx);
	P_GET_FLOAT(Ny);
	P_GET_FLOAT(Nz);
	P_GET_FLOAT(Pen);
	P_GET_FLOAT(Rest);
	P_GET_FLOAT(Fric);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (!R) return;
	if (R->ContactCount >= HBV3_MAX_CONTACTS)
	{
		R->ContactOverflow = 1;
		return;
	}
	{
		HBV3_Contact& C = R->Contacts[R->ContactCount++];
		appMemzero(&C, sizeof(C));
		C.point_x_m = R->State.pos_x_m;
		C.point_y_m = R->State.pos_y_m;
		C.point_z_m = R->State.pos_z_m;
		C.nx = Nx; C.ny = Ny; C.nz = Nz;
		C.penetration_m = Pen;
		C.restitution = Rest;
		C.friction = Fric;
		C.feature_id = (unsigned int)R->ContactCount;
	}
	unguardexec;
}

void AHBVehicleBridge3D::execNativeAddContactAtPoint(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeAddContactAtPoint);
	P_GET_FLOAT(Px); P_GET_FLOAT(Py); P_GET_FLOAT(Pz);
	P_GET_FLOAT(Nx); P_GET_FLOAT(Ny); P_GET_FLOAT(Nz);
	P_GET_FLOAT(Pen); P_GET_FLOAT(Rest); P_GET_FLOAT(Fric);
	P_GET_FLOAT(SurfaceVx); P_GET_FLOAT(SurfaceVy); P_GET_FLOAT(SurfaceVz);
	P_GET_INT(FeatureId);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (!R) return;
	if (R->ContactCount >= HBV3_MAX_CONTACTS)
	{
		R->ContactOverflow = 1;
		return;
	}
	{
		HBV3_Contact& C = R->Contacts[R->ContactCount++];
		appMemzero(&C, sizeof(C));
		C.point_x_m = Px; C.point_y_m = Py; C.point_z_m = Pz;
		C.nx = Nx; C.ny = Ny; C.nz = Nz;
		C.penetration_m = Pen; C.restitution = Rest; C.friction = Fric;
		C.surface_vel_x_mps = SurfaceVx;
		C.surface_vel_y_mps = SurfaceVy;
		C.surface_vel_z_mps = SurfaceVz;
		C.feature_id = FeatureId > 0 ? (unsigned int)FeatureId : 0u;
	}
	unguardexec;
}

void AHBVehicleBridge3D::execNativeApplyImpulseAtPoint(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeApplyImpulseAtPoint);
	P_GET_FLOAT(Jx); P_GET_FLOAT(Jy); P_GET_FLOAT(Jz);
	P_GET_FLOAT(Px); P_GET_FLOAT(Py); P_GET_FLOAT(Pz);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
 if(R&&R->V171Ready){
  HBU_State S=R->V171State;HBV3_State B;
  const double J[3]={Jx,Jy,Jz},P[3]={Px,Py,Pz};
  if(hbu_impulse_at_point(&R->V171Model,&S,J,P)&&hbu_export(&S,&B)){
   R->V171State=S;R->State=B;SyncOutputs3D(this);Ok=1;
  }
 }else
	if (R && HBV3_ApplyImpulseAtPoint(&R->Config, &R->State,
		Jx, Jy, Jz, Px, Py, Pz))
	{
		SyncOutputs3D(this);
		Ok = 1;
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeConfigureSuspensionPoint(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeConfigureSuspensionPoint);
	P_GET_INT(WheelIndex);
	P_GET_FLOAT(Ax); P_GET_FLOAT(Ay); P_GET_FLOAT(Az);
	P_GET_FLOAT(AxisX); P_GET_FLOAT(AxisY); P_GET_FLOAT(AxisZ);
	P_GET_FLOAT(RestLength); P_GET_FLOAT(MinLength); P_GET_FLOAT(MaxLength);
	P_GET_FLOAT(Spring); P_GET_FLOAT(DamperCompression);
	P_GET_FLOAT(DamperRebound); P_GET_FLOAT(BumpStop);
	P_GET_FLOAT(MinNormalAlignment);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R && WheelIndex >= 0 && WheelIndex < HBV3_SUSPENSION_POINTS)
	{
		HBV3_SuspensionConfig C;
		appMemzero(&C, sizeof(C));
		C.attachment_x_m = Ax; C.attachment_y_m = Ay; C.attachment_z_m = Az;
		C.axis_x_down = AxisX; C.axis_y_down = AxisY; C.axis_z_down = AxisZ;
		C.rest_length_m = RestLength; C.min_length_m = MinLength;
		C.max_length_m = MaxLength; C.spring_n_per_m = Spring;
		C.damper_compression_ns_per_m = DamperCompression;
		C.damper_rebound_ns_per_m = DamperRebound;
		C.bump_stop_n_per_m = BumpStop;
		C.min_normal_alignment = MinNormalAlignment;
		if (HBV3_ValidateSuspensionConfig(&C))
		{
			R->SuspensionPrepared = 0;
			R->SuspensionConfigs[WheelIndex] = C;
			R->SuspensionConfigured[WheelIndex] = 1;
			appMemzero(&R->SuspensionHits[WheelIndex],
				sizeof(R->SuspensionHits[WheelIndex]));
			appMemzero(&R->SuspensionOutputs[WheelIndex],
				sizeof(R->SuspensionOutputs[WheelIndex]));
			Ok = 1;
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeClearSuspensionHits(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeClearSuspensionHits);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R)
	{
		R->SuspensionPrepared = 0;
		appMemzero(R->SuspensionHits, sizeof(R->SuspensionHits));
	}
	unguardexec;
}

void AHBVehicleBridge3D::execNativeSetSuspensionHit(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeSetSuspensionHit);
	P_GET_INT(WheelIndex); P_GET_INT(ContactActive); P_GET_FLOAT(Length);
	P_GET_FLOAT(PointX); P_GET_FLOAT(PointY); P_GET_FLOAT(PointZ);
	P_GET_FLOAT(Nx); P_GET_FLOAT(Ny); P_GET_FLOAT(Nz);
	P_GET_FLOAT(SurfaceVx); P_GET_FLOAT(SurfaceVy); P_GET_FLOAT(SurfaceVz);
	P_GET_INT(FeatureId);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R && WheelIndex >= 0 && WheelIndex < HBV3_SUSPENSION_POINTS &&
		(ContactActive == 0 || ContactActive == 1))
	{
		HBV3_SuspensionHit H;
		appMemzero(&H, sizeof(H));
		H.has_contact = ContactActive;
		H.length_m = Length;
		H.point_x_m = PointX; H.point_y_m = PointY; H.point_z_m = PointZ;
		H.nx = Nx; H.ny = Ny; H.nz = Nz;
		H.surface_vel_x_mps = SurfaceVx;
		H.surface_vel_y_mps = SurfaceVy;
		H.surface_vel_z_mps = SurfaceVz;
		H.feature_id = FeatureId > 0 ? (unsigned int)FeatureId : 0u;
		R->SuspensionPrepared = 0;
		R->SuspensionHits[WheelIndex] = H;
		Ok = 1;
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

static UBOOL SuspensionConfigured(const FHBV3Runtime* R)
{
	for (INT i = 0; i < 4; ++i)
		if (!R->SuspensionConfigured[i]) return 0;
 if (R->SuspensionConfigured[4] != R->SuspensionConfigured[5]) return 0;
	return 1;
}

void AHBVehicleBridge3D::execV14SetJounce(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV14SetJounce);
 P_GET_UBOOL(Enable);P_GET_INT(Wheels);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);
 if(R){R->V14StaticLoad=Enable&&(Wheels==4||Wheels==6)?R->Config.mass_kg*9.81f/Wheels:0;R->SuspensionPrepared=0;}
 unguardexec;
}
void AHBVehicleBridge3D::execV14Ack(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV14Ack);
 P_GET_FLOAT(A);P_GET_FLOAT(B);P_GET_FLOAT(L);P_GET_FLOAT(Blend);P_FINISH;
 *(FLOAT*)Result=h14_ack(A,B,L,Blend);
 unguardexec;
}
void AHBVehicleBridge3D::execV14Relax(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV14Relax);
 P_GET_FLOAT(A);P_GET_FLOAT(B);P_GET_FLOAT(S);P_GET_FLOAT(DT);P_FINISH;
 *(FLOAT*)Result=h14_relax(A,B,S,DT);
 unguardexec;
}
void AHBVehicleBridge3D::execNativePrepareSuspension(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativePrepareSuspension);
 FV15Scope V15(GetRuntime3D(this),2);
	P_FINISH;
	FHBV3Runtime* R = GetRuntime3D(this);
	UBOOL Ok = 0;
	if (R && bReady)
	{
		R->SuspensionPrepared = SuspensionConfigured(R) &&
			hb3_evaluate_suspension_mode(R->V14StaticLoad,&R->State, R->SuspensionConfigs,
				R->SuspensionHits, R->SuspensionOutputs, &R->PreparedSuspension);
		Ok = R->SuspensionPrepared;
		if (Ok) SyncOutputs3D(this);
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeV12Depth(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV12Depth);
 P_GET_VECTOR(P); P_GET_VECTOR(N); P_GET_VECTOR(H); P_GET_FLOAT(MaxDepth);
 P_FINISH;
 const float p[3]={P.X,P.Y,P.Z},n[3]={N.X,N.Y,N.Z},h[3]={H.X,H.Y,H.Z};
 *(FLOAT*)Result=hbv12_local_depth(p,n,h,MaxDepth);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV12WheelLength(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV12WheelLength);
 P_GET_VECTOR(D); P_GET_VECTOR(A); P_GET_VECTOR(N); P_GET_FLOAT(Radius); P_GET_FLOAT(MaxLength);
 P_FINISH;
 const float d[3]={D.X,D.Y,D.Z},a[3]={A.X,A.Y,A.Z},n[3]={N.X,N.Y,N.Z};
 *(FLOAT*)Result=hbv12_wheel_length(d,a,n,Radius,MaxLength);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV125LongForce(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV125LongForce);
 P_GET_FLOAT(Fx);P_GET_FLOAT(V);P_GET_FLOAT(Gas);P_GET_FLOAT(Brake);P_GET_FLOAT(Limit);
 P_FINISH;
 *(FLOAT*)Result=hbv125_long_force(Fx,V,Gas,Brake,Limit);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV125TractionScale(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV125TractionScale);
 P_GET_FLOAT(Slip);P_GET_FLOAT(Road);P_GET_FLOAT(Demand);P_FINISH;
 *(FLOAT*)Result=hbv125_traction_scale(Slip,Road,Demand);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV125Friction(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV125Friction);
 P_GET_VECTOR(F);P_GET_FLOAT(Priority);P_FINISH;
 hbv125_friction(&F.X,&F.Y,F.Z,Priority);
 F.Z=0;*(FVector*)Result=F;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV125Steer(FFrame& Stack, RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV125Steer);
 P_GET_FLOAT(Speed);P_GET_FLOAT(Wheelbase);P_GET_FLOAT(MaxAngle);
 P_GET_FLOAT(Low);P_GET_FLOAT(High);P_GET_FLOAT(Gain);P_FINISH;
 *(FLOAT*)Result=hbv125_steer(Speed,Wheelbase,MaxAngle,Low,High,Gain);
 unguardexec;
}
static int V13ReadNode(void* Context,int Index,HBCCD_Node* Out)
{
 UModel* M=(UModel*)Context;
 if(!M||Index<0||Index>=M->Nodes.Num())return 0;
 const FBspNode& N=M->Nodes(Index);
 Out->n[0]=N.Plane.X;Out->n[1]=N.Plane.Y;Out->n[2]=N.Plane.Z;Out->w=N.Plane.W;
 Out->front=N.iFront;Out->back=N.iBack;Out->csg=N.IsCsg()!=0;
 return 1;
}
static float V13Query(UModel* M,const float* A,const float* B,const HBCCD_Hull* Hull)
{
 if(!M)return -2;
 return hbccd_sweep(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,A,B,Hull,NULL);
}
static UModel* V13Model(AHBVehicleBridge3D* Self)
{
 ULevel* L=Self->GetLevel();return L?L->Model:NULL;
}
static void V13Pose(const HBV3_State& S,float* P,float* Q)
{
 P[0]=S.pos_x_m*52.5f;P[1]=S.pos_y_m*52.5f;P[2]=S.pos_z_m*52.5f;
 Q[0]=S.quat_w;Q[1]=S.quat_x;Q[2]=S.quat_y;Q[3]=S.quat_z;
}
void AHBVehicleBridge3D::execNativeV13Probe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV13Probe);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(A);P_GET_VECTOR(B);P_GET_VECTOR(H);P_FINISH;
 FVector Out(-2,-2,-2);UModel* M=V13Model(this);
 if(M){
  const float a[3]={A.X,A.Y,A.Z},b[3]={B.X,B.Y,B.Z},h[3]={H.X,H.Y,H.Z},q[4]={1,0,0,0};
  HBCCD_Hull Hull;FCheckResult Hit(1.f);
  Out.X=V13Query(M,a,b,NULL);
  if(A==B)Out.Y=M->PointCheck(Hit,NULL,A,FVector(0,0,0),0)?-1.f:0.f;
  else Out.Y=M->LineCheck(Hit,NULL,B,A,FVector(0,0,0),0)?-1.f:Hit.Time;
  if(hbccd_hull(&Hull,q,q,h))Out.Z=V13Query(M,a,b,&Hull);
 }
 *(FVector*)Result=Out;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV13Audit(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV13Audit);
 FV15Scope V15(GetRuntime3D(this),0);
 P_FINISH;
 FVector Out(-2,-2,-2);
 FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);
 if(R&&R->V13HasPrevious&&M){
  float a[3],b[3],q0[4],q1[4],p0[3],p1[3];
  const float half[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
  HBCCD_Hull h0,h1;
  V13Pose(R->V13PreviousState,a,q0);V13Pose(R->State,b,q1);
  Out.X=V13Query(M,a,b,NULL);
  if(hbccd_hull(&h0,q0,q1,half)&&hbccd_hull(&h1,q1,q1,half)){
   Out.Y=V13Query(M,a,b,&h0);
   Out.Z=-1.f;
   // Corner chords are evidence only, not a rotational sweep guarantee.
   if(Out.Y>=0.f){
    for(int i=0;i<8;i++){
     for(int j=0;j<3;j++){
      p0[j]=a[j];p1[j]=b[j];
      for(int k=0;k<3;k++){
       float s=(i&(1<<k))?half[k]:-half[k];
       p0[j]+=s*h0.axis[k][j];p1[j]+=s*h1.axis[k][j];
      }
     }
     float t=V13Query(M,p0,p1,NULL);
     if(t==-2.f){Out.Z=-2.f;break;}
     if(t>=0.f&&(Out.Z<0.f||t<Out.Z))Out.Z=t;
    }
   }
  }
 }
 *(FVector*)Result=Out;
 unguardexec;
}
static int V131Pose(UModel* M,const float* P,const float* Q,const float* Half,int* Work,float* Bound)
{
 HBCCD_Hull H;
 if(!M||!hbccd_hull(&H,Q,Q,Half))return -2;
 *Bound=V13Query(M,P,P,&H);
 // Do not skip exact classification on a negative bound: the tolerance band is wider.
 return hbconvex_pose(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,P,&H,0.05f,Work);
}
void AHBVehicleBridge3D::execNativeV131Probe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV131Probe);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(P);P_GET_VECTOR(H);P_FINISH;
 const float a[3]={P.X,P.Y,P.Z},half[3]={H.X,H.Y,H.Z},q[4]={1,0,0,0};
 int work=0;float bound=-2;
 int result=V131Pose(V13Model(this),a,q,half,&work,&bound);
 *(FVector*)Result=FVector((FLOAT)result,bound,(FLOAT)work);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV131Audit(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV131Audit);
 FV15Scope V15(GetRuntime3D(this),0);
 P_FINISH;
 FVector Out(-2,-2,-2);
 FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);
 if(R&&R->V13HasPrevious&&M){
  float a[3],b[3],q0[4],q1[4],bound=-2;
  const float half[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
  int work=0;
  V13Pose(R->V13PreviousState,a,q0);V13Pose(R->State,b,q1);
  Out.X=(FLOAT)V131Pose(M,a,q0,half,&work,&bound);
  Out.Y=(FLOAT)V131Pose(M,b,q1,half,&work,&bound);
  Out.Z=bound;
 }
 *(FVector*)Result=Out;
 unguardexec;
}
static FVector V132Motion(UModel* M,const float* A,const float* B,const float* Q0,const float* Q1,const float* H)
{
 if(!M)return FVector(-2,0,1);
 int calls=0,uncertain=0;
 float t=hbmotion_query(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,A,B,Q0,Q1,H,0.05f,48,&calls,&uncertain);
 return FVector(t,(FLOAT)calls,(FLOAT)uncertain);
}
void AHBVehicleBridge3D::execNativeV132Probe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV132Probe);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(A);P_GET_VECTOR(B);P_GET_VECTOR(H);P_FINISH;
 const float a[3]={A.X,A.Y,A.Z},b[3]={B.X,B.Y,B.Z},h[3]={H.X,H.Y,H.Z},q[4]={1,0,0,0};
 *(FVector*)Result=V132Motion(V13Model(this),a,b,q,q,h);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV132Audit(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV132Audit);
 FV15Scope V15(GetRuntime3D(this),0);
 P_FINISH;
 FVector Out(-2,0,1);
 FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);
 if(R&&R->V13HasPrevious&&M){
  float a[3],b[3],q0[4],q1[4];
  const float h[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
  V13Pose(R->V13PreviousState,a,q0);V13Pose(R->State,b,q1);
  Out=V132Motion(M,a,b,q0,q1,h);
 }
 *(FVector*)Result=Out;
 unguardexec;
}
static float V133Point(UModel* M,const FVector& P)
{
 const float p[3]={P.X,P.Y,P.Z};
 return V13Query(M,p,p,NULL);
}
// Recover a finite BSP boundary from a point chord, not a COM proxy.
/* V15.3A: read-only wheel-volume contact candidates. Do not feed the
 * chassis solver until the separate suspension degree of freedom exists.
 * The proxy consists of nine inscribed spheres, so a clear sample is not
 * proof that the full cylinder is clear. No CCD in this pass. */
/* Bounded per-body immutable collision-asset cache. Cache stores only
 * copies of triangle bounds. Engine pointers are identity keys, never
 * dereferenced after eviction. No caching of mutable world BSP nodes. */
struct FV154SpatialEntry{
 const FCollisionModel* Model;const void* Tris;const void* Verts;
 INT NV,NT;DWORD Age;HBBVH_Index Tree;
};
struct FV154SpatialCache{FV154SpatialEntry Entries[8];DWORD Clock;};
static void V154FreeSpatial(FHBV3Runtime* R){
 if(!R||!R->V154Spatial)return;
 FV154SpatialCache* C=(FV154SpatialCache*)R->V154Spatial;
 for(INT I=0;I<8;I++)hbbvh_free(&C->Entries[I].Tree);
 delete C;R->V154Spatial=NULL;
}
static HBBVH_Box V154Box(const FBox& B){
 HBBVH_Box X={{B.Min.X,B.Min.Y,B.Min.Z},{B.Max.X,B.Max.Y,B.Max.Z}};return X;
}
static HBBVH_Index* V154MeshIndex(FHBV3Runtime* R,FCollisionModel* M){
 if(!R||R->V154SpatialDisabled||!M||!M->Tris.Num()||!M->Verts.Num()||M->Tris.Num()>100000||GIsEditor)return NULL;
 if(!R->V154Spatial){FV154SpatialCache* C=new FV154SpatialCache;appMemzero(C,sizeof(*C));R->V154Spatial=C;}
 FV154SpatialCache* C=(FV154SpatialCache*)R->V154Spatial;
 DWORD Age=++C->Clock;INT Slot=0;
 for(INT I=0;I<8;I++){
  FV154SpatialEntry& E=C->Entries[I];
  if(E.Model==M&&E.Tris==&M->Tris(0)&&E.Verts==&M->Verts(0)&&E.NV==M->Verts.Num()&&E.NT==M->Tris.Num()&&E.Tree.nodes){E.Age=Age;return &E.Tree;}
  if(E.Model==M){Slot=I;break;}
  if(E.Age<C->Entries[Slot].Age)Slot=I;
 }
 FV154SpatialEntry& E=C->Entries[Slot];hbbvh_free(&E.Tree);appMemzero(&E,sizeof(E));
 const INT N=M->Tris.Num();
 HBBVH_Box* B=(HBBVH_Box*)malloc(sizeof(HBBVH_Box)*N);if(!B)return NULL;
 bool Valid=true;
 for(INT I=0;I<N;I++){
  FBox Box(0);const FCollisionTriangle& T=M->Tris(I);
  for(INT J=0;J<3;J++){INT V=T.Verts[J];if(V<0||V>=M->Verts.Num()){Valid=false;break;}Box+=M->Verts(V);}
  if(!Valid)break;B[I]=V154Box(Box);
 }
 const bool Ok=Valid&&hbbvh_build(&E.Tree,B,N);free(B);if(!Ok)return NULL;
 E.Model=M;E.Tris=&M->Tris(0);E.Verts=&M->Verts(0);E.NV=M->Verts.Num();E.NT=N;E.Age=Age;R->V154BVHBuilds++;return &E.Tree;
}
struct FV153Query {
 float Centers[9][3],Radius;
 FVector Center;
 FLOAT RadiusUU;
 INT Counts[4],Tested,Unknown,Backfaces,Meshes, Terrains, Movers;
 FLOAT Peak[4];
 HBVolContact Best[4];
 bool Active;FHBV3Runtime* Runtime;const TArray<INT>* V159Local;FVector V159Support;FCollisionModel* V160Mesh;const TArray<INT>* V160Local;
 INT ManifoldCount;
 HBVolContact Manifold[4];
 FBox Bounds;
 FV153Query():Radius(0),Center(0,0,0),RadiusUU(0),Tested(0),Unknown(0),Backfaces(0),Meshes(0),Terrains(0),Movers(0),Active(false),Runtime(NULL),V159Local(NULL),V159Support(0,0,0),V160Mesh(NULL),V160Local(NULL),ManifoldCount(0),Bounds(0){
  appMemzero(Counts,sizeof(Counts));appMemzero(Peak,sizeof(Peak));appMemzero(Best,sizeof(Best));
 }
};
static bool V153BoxOverlap(const FBox& A,const FBox& B){
 return A.IsValid&&B.IsValid&&A.Min.X<=B.Max.X&&A.Max.X>=B.Min.X&&A.Min.Y<=B.Max.Y&&A.Max.Y>=B.Min.Y&&A.Min.Z<=B.Max.Z&&A.Max.Z>=B.Min.Z;
}
// Contact topology for immutable WORLD BSP only. Adjacency is geometric,
// including T-junctions; never infer a neighbour solely from iSurf.
// Class 1 coplanar seam, 2 shallow convex, 3 shallow concave,
// 4 sharp convex, 5 sharp concave, 6 ambiguous. Only 1..3 can weld.
static bool V159Polygon(UModel* M,INT I,FVector* V,INT& Count,FVector& N,FVector& Mid,FBox& Box){
 const FBspNode& D=M->Nodes(I);
 if(D.NumVertices<3||D.NumVertices>FBspNode::MAX_FINAL_VERTICES||D.iSurf<0||D.iSurf>=M->Surfs.Num()||D.iVertPool<0||D.iVertPool+D.NumVertices>M->Verts.Num()||(M->Surfs(D.iSurf).PolyFlags&PF_NotSolid))return false;
 Count=D.NumVertices;N=FVector(D.Plane.X,D.Plane.Y,D.Plane.Z).SafeNormalSlow();Mid=FVector(0,0,0);
 if((N|N)<.9f)return false;
 for(INT J=0;J<Count;J++){INT K=M->Verts(D.iVertPool+J).pVertex;if(K<0||K>=M->Points.Num())return false;V[J]=M->Points(K);Mid+=V[J];Box+=V[J];}
 Mid=Mid/Count;return true;
}
static INT V159EdgeAt(const FVector* V,INT Count,const FVector& P,FVector& Axis){
 INT Edges=0;
 for(INT J=0;J<Count;J++){
  FVector E=V[(J+1)%Count]-V[J];float L=E|E;if(L<.0001f)continue;
  float T=Clamp(((P-V[J])|E)/L,0.f,1.f);
  if((P-V[J]-E*T).Size()<=.22f){Axis=E.SafeNormalSlow();Edges++;}
 }
 return Edges;
}
static bool V159Exposed(UModel* M,const FVector& P,const FVector& Mid,const FVector& N){
 // Move a small distance into polygon interior, not an arbitrary global offset.
 FVector D=Mid-P;float L=D.Size();if(L<.001f)return false;
 FVector C=P+D*Min(.02f,2.f/L);
 return V133Point(M,C+N*.5f)==-1.f&&V133Point(M,C-N*.5f)==0.f;
}
// Shared topology policy: face normals must form a locally continuous
// boundary. Only proven shallow seams can enter the support-normal gate.
static INT V160Pair(const FVector& N,const FVector& Q,const FVector& P,const FVector& Mid,const FVector& CM,const FVector& E){
 FVector A=Mid-P-E*((Mid-P)|E),C=CM-P-E*((CM-P)|E);
 if(A.Size()<.05f||C.Size()<.05f||(A.SafeNormalSlow()|C.SafeNormalSlow())>-.5f)return 0;
 float Dot=N|Q,S1=(CM-P)|N,S2=(Mid-P)|Q;
 if(Dot>.9999f&&Abs(S1)<.25f&&Abs(S2)<.25f)return 1;
 if(S1<-.1f&&S2<-.1f)return Dot>=.9659258f?2:4;
 if(S1>.1f&&S2>.1f)return Dot>=.9659258f?3:5;
 return 6;
}
static FVector V160Weld(const FVector& N,const FVector& Other,const FVector& Radial,INT Class){
 float A=Radial|N,B=Radial|Other,D=N|Other;
 FVector Weld=A>=B?N:Other;
 if(Class==2&&D<.9999f){
  float X=(A-D*B)/(1-D*D),Y=(B-D*A)/(1-D*D);
  if(X>=0&&Y>=0){FVector W=(N*X+Other*Y).SafeNormalSlow();if((W|W)>.9f)Weld=W;}
 }
 return Weld;
}
static bool V160TriData(FCollisionModel* M,AActor* Owner,INT Kind,INT I,FVector* V,FVector& N){
 if(!M||!Owner||I<0||I>=M->Tris.Num())return false;
 const FCollisionTriangle& T=M->Tris(I);const FCoords W=Owner->ToLocal().Inverse();
 for(INT J=0;J<3;J++){INT K=T.Verts[J];if(K<0||K>=M->Verts.Num())return false;V[J]=M->Verts(K);if(Kind==HBVOL_MESH)V[J]=V[J].TransformPointBy(W);}
 N=FVector(T.LocalPlane.X,T.LocalPlane.Y,T.LocalPlane.Z);
 if(Kind==HBVOL_MESH){
  FVector C=(M->Verts(T.Verts[1])-M->Verts(T.Verts[0]))^(M->Verts(T.Verts[2])-M->Verts(T.Verts[0]));
  N=((V[1]-V[0])^(V[2]-V[0])).SafeNormalSlow()*((C|N)>=0?1.f:-1.f);
 }else{
  FVector Up=FVector(0,0,1).TransformVectorBy(W).SafeNormalSlow();
  if(((ATerrainInfo*)Owner)->bIsCeiling)Up=-Up;
  if((N|Up)<0)N=-N;
 }
 N=N.SafeNormalSlow();return (N|N)>.9f;
}
static INT V160TriangleClass(FCollisionModel* M,AActor* Owner,INT Kind,INT Node,const FVector& P,const FVector& Radial,const TArray<INT>* Local,FVector& Weld,INT& Neighbor){
 FVector V[3],N,E;Neighbor=-1;
 if(!V160TriData(M,Owner,Kind,Node,V,N)||V159EdgeAt(V,3,P,E)!=1)return 6;
 FVector Mid=(V[0]+V[1]+V[2])/3.f,Other(0,0,0);INT Class=6;
 // Live path requires bounded local BVH candidates. Full scan is
 // reserved for explicit offline inspection.
 for(INT K=0;K<(Local?Local->Num():M->Tris.Num());K++){
  INT I=Local?(*Local)(K):K;if(I==Node)continue;
  FVector W[3],Q,F;if(!V160TriData(M,Owner,Kind,I,W,Q))continue;
  if(Abs((P-W[0])|Q)>.25f||V159EdgeAt(W,3,P,F)!=1||Abs(E|F)<.999f)continue;
  FVector CM=(W[0]+W[1]+W[2])/3.f;
  INT Type=V160Pair(N,Q,P,Mid,CM,E);if(!Type)continue;
  if(Neighbor>=0&&(Other|Q)<.9999f)return 6;
  Neighbor=I;Other=Q;Class=Type;
 }
 if(Neighbor<0)return 6;
 if(Class>=1&&Class<=3)Weld=V160Weld(N,Other,Radial,Class);
 return Class;
}
static INT V159Classify(UModel* M,INT Node,const FVector& P,const FVector& Radial,const TArray<INT>* Local,FVector& Weld){
 FVector V[FBspNode::MAX_FINAL_VERTICES],N,Mid,E;FBox B(0);INT NV=0;
 if(!V159Polygon(M,Node,V,NV,N,Mid,B))return 6;
 INT EC=V159EdgeAt(V,NV,P,E);
 if(!EC){if(!V159Exposed(M,P,Mid,N))return 6;Weld=N;return 1;} // internal triangle fan edge
 if(EC!=1||!V159Exposed(M,P,Mid,N))return 6;
 INT Found=-1,Class=6;FVector Other(0,0,0);
 for(INT K=0;K<(Local?Local->Num():M->Nodes.Num());K++){
  INT I=Local?(*Local)(K):K;if(I==Node)continue;
  const FBspNode& D=M->Nodes(I);FVector PN(D.Plane.X,D.Plane.Y,D.Plane.Z);
  if(Abs((PN|P)-D.Plane.W)>.25f)continue;
  FVector W[FBspNode::MAX_FINAL_VERTICES],Q,CM,F;FBox X(0);INT NW=0;
  if(!V159Polygon(M,I,W,NW,Q,CM,X)||V159EdgeAt(W,NW,P,F)!=1||Abs(E|F)<.999f||!V159Exposed(M,P,CM,Q))continue;
  // Ensure the two polygons extend to opposite sides of the common edge.
  INT Type=V160Pair(N,Q,P,Mid,CM,E);if(!Type)continue;
  if(Found>=0&&(Other|Q)<.9999f)return 6; // nonmanifold ambiguity
  Found=I;Other=Q;Class=Type;
 }
 if(Found<0)return 6;
 if(Class>=1&&Class<=3){
  // Closest direction in the positive cone of the exposed face normals.
  // Never extrapolate a tangent as a blocking normal. Concave seam uses
  // a face normal, not a fictional convex rounded edge.
  Weld=V160Weld(N,Other,Radial,Class);
 }
 return Class;
}
static void V153Tri(FV153Query& Q,const FVector& A,const FVector& B,const FVector& C,FVector N,INT Kind,INT Primitive,UModel* BSP,AActor* Owner,bool TwoSided){
 FBox Box(0);Box+=A;Box+=B;Box+=C;if(!V153BoxOverlap(Q.Bounds,Box))return;
 const FLOAT NL=N.Size();if(NL<0.5f||NL>2.f){Q.Unknown++;return;}N=N/NL;
 const float a[3]={A.X/52.5f,A.Y/52.5f,A.Z/52.5f},b[3]={B.X/52.5f,B.Y/52.5f,B.Z/52.5f},c[3]={C.X/52.5f,C.Y/52.5f,C.Z/52.5f},n[3]={N.X,N.Y,N.Z};
 bool Verified=false,Rejected=false;
 for(INT I=0;I<9;I++){
  HBVolContact H;Q.Tested++;
  INT Result=hbvol_sphere_triangle(Q.Centers[I],Q.Radius,a,b,c,n,TwoSided,&H);
  if(Result==-2){Q.Backfaces++;continue;}
  if(Result<0){Q.Unknown++;continue;}if(!Result)continue;
  if(BSP&&!Verified&&!Rejected){
   // The node polygon may be an internal CSG splitter. Confirm the
   // local face has solid on one side and empty space on the other.
   FVector P(H.solver.point_x_m*52.5f,H.solver.point_y_m*52.5f,H.solver.point_z_m*52.5f);
   P=P*0.98f+(A+B+C)*(0.02f/3.f);
   FVector F=P+N*0.5f,G=P-N*0.5f;
   if(Owner){const FCoords L=Owner->ToLocal();F=F.TransformPointBy(L);G=G.TransformPointBy(L);}
   Verified=V133Point(BSP,F)==-1.f&&V133Point(BSP,G)==0.f;
   Rejected=!Verified;if(Rejected)Q.Unknown++;
  }
  if(BSP&&!Verified)continue;
  H.geometry=Kind;H.sphere=I;H.wheel=-1;H.primitive=(unsigned int)Primitive;
  if(Q.Active&&Q.Runtime&&Q.Runtime->V159Enabled&&Kind==HBVOL_BSP&&BSP&&!Owner){
   FVector P(H.solver.point_x_m*52.5f,H.solver.point_y_m*52.5f,H.solver.point_z_m*52.5f);
   FVector Rad(H.solver.nx,H.solver.ny,H.solver.nz),W=N;
   // Unlike the legacy one-verification-per-triangle path, reject a
   // locally buried candidate only when BOTH sides are verified solid.
   FVector Inner=P*.98f+(A+B+C)*(.02f/3.f);
   if(V133Point(BSP,Inner+N*.5f)==0.f&&V133Point(BSP,Inner-N*.5f)==0.f){Q.Runtime->V159Removed++;continue;}
   if((Rad|N)<.9999f){
    // If the actual contact is inside an exposed coplanar continuation,
    // a triangle fan seam cannot manufacture a lateral wall.
    INT Class=V159Classify(BSP,Primitive,P,Rad,Q.V159Local,W);
    Q.Runtime->V159Class[Class]++;
    if(Class>=1&&Class<=3&&(W|Rad)<.7071068f&&W.Z>.65f&&N.Z>.65f&&(W|Q.V159Support)>.95f){
     H.solver.nx=W.X;H.solver.ny=W.Y;H.solver.nz=W.Z;Q.Runtime->V159Welded++;
    }
   }
  }
  if(Q.Active&&Q.Runtime&&Q.Runtime->V160Enabled&&Q.V160Mesh&&Q.V160Local&&Owner&&(Kind==HBVOL_TERRAIN||Kind==HBVOL_MESH)){
   FVector Rad(H.solver.nx,H.solver.ny,H.solver.nz),W=N;
   if((Rad|N)<.9999f){
    FVector P(H.solver.point_x_m*52.5f,H.solver.point_y_m*52.5f,H.solver.point_z_m*52.5f);
    INT Neighbor=-1,Class=V160TriangleClass(Q.V160Mesh,Owner,Kind,Primitive,P,Rad,Q.V160Local,W,Neighbor);
    Q.Runtime->V160Class[Class]++;
    // No unconditional smoothing. Ground ownership, actual neighbour,
    // steep-wall preservation and existing primitive verification.
    if(Class>=1&&Class<=3&&(W|Rad)<.7071068f&&W.Z>.65f&&N.Z>.65f&&(W|Q.V159Support)>.95f){
     if(Kind==HBVOL_TERRAIN){H.solver.nx=W.X;H.solver.ny=W.Y;H.solver.nz=W.Z;Q.Runtime->V160TerrainWeld++;}
     else{
      // Two-sided mesh requires agreement with the actual collision face.
      FCheckResult Check(1.f);
      if(!Owner->GetPrimitive()->LineCheck(Check,Owner,P-W*3.f,P+W*3.f,FVector(0,0,0),0)&&(Check.Normal|W)>.95f&&(Check.Location-P).Size()<1.f){
       H.solver.nx=W.X;H.solver.ny=W.Y;H.solver.nz=W.Z;Q.Runtime->V160MeshWeld++;
      }
     }
    }
   }
  }
  if(Q.Active){
   // For two-sided meshes a candidate must agree with the actual
   // collision primitive. Reject internal/false face candidates.
   if(Kind==HBVOL_MESH){
    if(!Owner)continue;
    FVector P(H.solver.point_x_m*52.5f,H.solver.point_y_m*52.5f,H.solver.point_z_m*52.5f);
    FVector D(H.solver.nx,H.solver.ny,H.solver.nz);
    FCheckResult Check(1.f);
    if(Owner->GetPrimitive()->LineCheck(Check,Owner,P-D*3.f,P+D*3.f,FVector(0,0,0),0) || (Check.Normal|D)<0.6f || (Check.Location-P).Size()>4.f){Q.Unknown++;continue;}
   }
   INT Slot=-1;FLOAT Lowest=1e9f;INT Weak=0;
   for(INT K=0;K<Q.ManifoldCount;K++){
    const HBV3_Contact& V=Q.Manifold[K].solver;
    if(V.nx*H.solver.nx+V.ny*H.solver.ny+V.nz*H.solver.nz>0.96f){Slot=K;break;}
    if(V.penetration_m<Lowest){Lowest=V.penetration_m;Weak=K;}
   }
   if(Slot<0 && Q.ManifoldCount<4){Q.Manifold[Q.ManifoldCount++]=H;}
   else if(Slot>=0){if(H.solver.penetration_m>Q.Manifold[Slot].solver.penetration_m)Q.Manifold[Slot]=H;}
   else if(H.solver.penetration_m>Lowest)Q.Manifold[Weak]=H;
  }
  Q.Counts[Kind-1]++;
  if(H.solver.penetration_m>Q.Peak[Kind-1]){Q.Peak[Kind-1]=H.solver.penetration_m;Q.Best[Kind-1]=H;}
 }
}
static void V153BSP(FV153Query& Q,UModel* M,AActor* Owner,INT Kind){
 if(!M||!M->Nodes.Num()){Q.Unknown++;return;}
 const FCoords W=Owner?Owner->ToWorld():GMath.UnitCoords;
 TArray<INT> Local;
 const bool Topology=!Owner&&Q.Active&&Q.Runtime&&Q.Runtime->V159Enabled;
 if(Topology){
  for(INT I=0;I<M->Nodes.Num();I++){
   const FBspNode& D=M->Nodes(I);
   if(Abs((FVector(D.Plane.X,D.Plane.Y,D.Plane.Z)|Q.Center)-D.Plane.W)>Q.RadiusUU+1.f)continue;
   FVector V[FBspNode::MAX_FINAL_VERTICES],N,Mid;FBox B(0);INT NV=0;
   if(V159Polygon(M,I,V,NV,N,Mid,B)&&V153BoxOverlap(Q.Bounds,B))Local.AddItem(I);
  }
  Q.V159Local=&Local;
 }
 // Start with a simple read-only scan. Local spatial index is a later step.
 // Never assume a non-solid rendering polygon is a contact.
 for(INT Index=0;Index<(Topology?Local.Num():M->Nodes.Num());Index++){
  INT I=Topology?Local(Index):Index;
  const FBspNode& D=M->Nodes(I);
  if(D.NumVertices<3||D.NumVertices>FBspNode::MAX_FINAL_VERTICES||D.iSurf<0||D.iSurf>=M->Surfs.Num())continue;
  if(M->Surfs(D.iSurf).PolyFlags&PF_NotSolid)continue;
  if(D.iVertPool<0||D.iVertPool+D.NumVertices>M->Verts.Num()){Q.Unknown++;continue;}
  FVector N(D.Plane.X,D.Plane.Y,D.Plane.Z);
  if(!Owner && Abs((N|Q.Center)-D.Plane.W)>Q.RadiusUU+1.f)continue;
  FVector V[FBspNode::MAX_FINAL_VERTICES];FBox Box(0);bool Good=true;
  for(INT J=0;J<D.NumVertices;J++){
   INT P=M->Verts(D.iVertPool+J).pVertex;if(P<0||P>=M->Points.Num()){Good=false;break;}
   V[J]=M->Points(P);if(Owner)V[J]=V[J].TransformPointBy(W);Box+=V[J];
  }
  if(!Good){Q.Unknown++;continue;}if(!V153BoxOverlap(Q.Bounds,Box))continue;
  if(Owner)N=N.TransformVectorBy(W).SafeNormalSlow();
  for(INT J=1;J+1<D.NumVertices;J++)V153Tri(Q,V[0],V[J],V[J+1],N,Kind,I,M,Owner,false);
 }
 Q.V159Local=NULL;
}
static void V154MeshTri(FV153Query& Q,FCollisionModel* M,AActor* Owner,INT Kind,bool WorldSpace,const FCoords& W,INT I){
  const FCollisionTriangle& T=M->Tris(I);FVector V[3];bool Good=true;
  for(INT J=0;J<3;J++){INT P=T.Verts[J];if(P<0||P>=M->Verts.Num()){Good=false;break;}V[J]=M->Verts(P);if(!WorldSpace)V[J]=V[J].TransformPointBy(W);}
  if(!Good){Q.Unknown++;return;}
  FVector N(T.LocalPlane.X,T.LocalPlane.Y,T.LocalPlane.Z);
  if(!WorldSpace){
   // World plane normal from transformed triangle, orient using the
   // original collision normal, not interpolated render normals.
   FVector LocalCross=(M->Verts(T.Verts[1])-M->Verts(T.Verts[0]))^(M->Verts(T.Verts[2])-M->Verts(T.Verts[0]));
   N=((V[1]-V[0])^(V[2]-V[0])).SafeNormalSlow()*((LocalCross|N)>=0?1.f:-1.f);
  }
  if(Kind==HBVOL_TERRAIN){
   // UTerrainMesh collision triangles use the internal winding, not
   // necessarily the outward normal returned by engine LineCheck.
   FVector Up=FVector(0,0,1).TransformVectorBy(Owner->ToLocal().Inverse()).SafeNormalSlow();
   if(((ATerrainInfo*)Owner)->bIsCeiling)Up=-Up;
   if((N|Up)<0)N=-N;
  }
  V153Tri(Q,V[0],V[1],V[2],N,Kind,I,NULL,Owner,Kind==HBVOL_MESH);
}
struct FV154MeshVisits{TArray<INT>* Indices;};
static void V154Visit(void* C,int I){((FV154MeshVisits*)C)->Indices->AddItem(I);}
static int V154CompareInt(const void* A,const void* B){INT X=*(const INT*)A,Y=*(const INT*)B;return X<Y?-1:X>Y?1:0;}
static void V153CollisionMesh(FV153Query& Q,FCollisionModel* M,AActor* Owner,INT Kind,bool WorldSpace){
 if(!M||!M->Tris.Num()){Q.Unknown++;return;}
 const FCoords W=Owner->ToLocal().Inverse();
 HBBVH_Index* Tree=Owner->bStatic?V154MeshIndex(Q.Runtime,M):NULL;
 if(Tree){
  FBox Local(0);const FCoords ToLocal=Owner->ToLocal();
  for(INT I=0;I<8;I++){
   FVector V((I&1)?Q.Bounds.Max.X:Q.Bounds.Min.X,(I&2)?Q.Bounds.Max.Y:Q.Bounds.Min.Y,(I&4)?Q.Bounds.Max.Z:Q.Bounds.Min.Z);
   Local+=WorldSpace?V:V.TransformPointBy(ToLocal);
  }
  Local.Min-=FVector(0.01f,0.01f,0.01f);Local.Max+=FVector(0.01f,0.01f,0.01f);
  HBBVH_Box B=V154Box(Local);TArray<INT> Indices;FV154MeshVisits V={&Indices};
  INT N=hbbvh_query(Tree,&B,V154Visit,&V);
  if(N>=0){
   Q.Runtime->V154BVHQueries++;Q.Runtime->V154BVHCandidates+=N;Q.Runtime->V154BVHScanned+=M->Tris.Num();
   if(N>1)qsort(&Indices(0),N,sizeof(INT),V154CompareInt);
   Q.V160Mesh=M;Q.V160Local=&Indices;for(INT I=0;I<N;I++)V154MeshTri(Q,M,Owner,Kind,WorldSpace,W,Indices(I));Q.V160Local=NULL;Q.V160Mesh=NULL;return;
  }
 }
 for(INT I=0;I<M->Tris.Num();I++)V154MeshTri(Q,M,Owner,Kind,WorldSpace,W,I);
}
static void V154Scene(FV153Query& Q,ULevel* L,AActor* Context,AActor* Filter){
 if(!Filter||Filter->IsA(ALevelInfo::StaticClass()))V153BSP(Q,L->Model,NULL,HBVOL_BSP);
 for(INT I=0;I<L->Actors.Num();I++){
  AActor* A=L->Actors(I);if(!A||A==Context||(Filter&&A!=Filter)||A->bDeleteMe||!A->bCollideActors||!A->bBlockActors||!A->bBlockNonZeroExtentTraces)continue;

  UPrimitive* P=A->GetPrimitive();if(!P)continue;
  const bool Terrain=A->IsA(ATerrainInfo::StaticClass());
  const bool Mesh=!Terrain&&P->IsA(UMesh::StaticClass())&&(A->bIsStaticMesh||A->IsA(AStaticMeshActor::StaticClass()));
  const bool Mover=A->IsA(AMover::StaticClass());
  if(!Terrain&&!Mesh&&!Mover){if(Filter)Q.Unknown++;continue;}
  FBox PB=P->GetCollisionBoundingBox(A);
  if(!V153BoxOverlap(Q.Bounds,PB)){if(Filter)Q.Unknown++;continue;}if(Q.Active&&!Mover&&!A->bStatic){Q.Unknown++;continue;}
  if(Terrain){
   Q.Terrains++;
   UTerrainMesh* T=((ATerrainInfo*)A)->TerrainPrimitive;
   if(!T||((ATerrainInfo*)A)->bSimpleCollision){Q.Unknown++;continue;}
   V153CollisionMesh(Q,T->RealCollision.Collision,A,HBVOL_TERRAIN,true);
  }else if(Mover){
   Q.Movers++;
   // First pass only rigid, nonmirrored stationary movers.
   if(((AMover*)A)->bInterpolating||(A->Velocity|A->Velocity)>0.01f||Abs(A->DrawScale-1.f)>0.001f||A->DrawScale3D!=FVector(1,1,1)){Q.Unknown++;continue;}
   V153BSP(Q,((AMover*)A)->Brush,A,HBVOL_MOVER);
  }else{
   Q.Meshes++;UMesh* S=(UMesh*)P;
   const UStaticMesh* SM=S->IsA(UStaticMesh::StaticClass())?(UStaticMesh*)S:NULL;
   if((SM&&(SM->bUseSimpleLineCheck||SM->bUseSimpleBoxLineCheck))||!A->bUseMeshCollision||S->CollisionShape||A->DrawScale<=0.f||A->DrawScale3D.X<=0||A->DrawScale3D.Y<=0||A->DrawScale3D.Z<=0){Q.Unknown++;continue;}
   V153CollisionMesh(Q,S->RealCollision.Collision,A,HBVOL_MESH,false);
  }
 }
}
void AHBVehicleBridge3D::execV153WheelProbe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV153WheelProbe);
 P_GET_OBJECT(AActor,Context);P_GET_VECTOR(Center);P_GET_VECTOR(RollDir);P_GET_VECTOR(Up);P_GET_FLOAT(RadiusUU);P_GET_FLOAT(HalfWidthUU);
 P_GET_VECTOR_REF(Contacts);P_GET_VECTOR_REF(Details);P_GET_OBJECT(AActor,Filter);P_FINISH;
 *(FVector*)Result=FVector(-1,-1,-1);
 if(Contacts)*Contacts=FVector(0,0,0);if(Details)*Details=FVector(0,0,0);
 ULevel* L=Context?Context->GetLevel():NULL;
 if(!L||!Contacts||!Details||RadiusUU<=0||HalfWidthUU<=0)return;
 FV153Query Q;Q.Runtime=GetRuntime3D(this);Q.Center=Center;Q.RadiusUU=RadiusUU;const float r=Max(RadiusUU,HalfWidthUU);
 const float c[3]={Center.X/52.5f,Center.Y/52.5f,Center.Z/52.5f},f[3]={RollDir.X,RollDir.Y,RollDir.Z},u[3]={Up.X,Up.Y,Up.Z};
 if(!hbvol_wheel_spheres(c,f,u,RadiusUU/52.5f,HalfWidthUU/52.5f,Q.Centers,&Q.Radius))return;
 Q.Bounds=FBox(Center-FVector(r,r,r),Center+FVector(r,r,r));
 V154Scene(Q,L,Context,Filter);
 *Contacts=FVector(Q.Counts[0],Q.Counts[1],Q.Counts[2]);
 *Details=FVector(Q.Counts[3],Q.Unknown+Q.Backfaces,Q.Tested);
 *(FVector*)Result=FVector(Max(Max(Q.Peak[0],Q.Peak[1]),Max(Q.Peak[2],Q.Peak[3]))*52.5f,Q.Meshes,Q.Terrains);
 unguardexec;
}
static bool V133Contact(UModel* M,const FVector& A,const FVector& B,FVector& P,FVector& N,float& T)
{
 if(!M||V133Point(M,A)!=-1.f||V133Point(M,B)!=0.f)return false;
 const float a[3]={A.X,A.Y,A.Z},b[3]={B.X,B.Y,B.Z};
 T=V13Query(M,a,b,NULL);
 if(T<0.f||T>1.f)return false;
 FCheckResult Hit(1.f);
 if(M->LineCheck(Hit,NULL,B,A,FVector(0,0,0),0))return false;
 N=Hit.Normal;
 float len=appSqrt(N.X*N.X+N.Y*N.Y+N.Z*N.Z);
 if(len<0.9f||len>1.1f)return false;
 N=N/len;P=A+(B-A)*T;
 if(((B-A)|N)>=-0.001f)return false;
 // Raw plane point and engine normal must agree on free/solid sides.
 if(V133Point(M,P+N*0.5f)!=-1.f||V133Point(M,P-N*0.5f)!=0.f)return false;
 return true;
}
void AHBVehicleBridge3D::execNativeV133Probe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV133Probe);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(A);P_GET_VECTOR(B);P_FINISH;
 FVector P,N;float t=-1;
 *(FVector*)Result=V133Contact(V13Model(this),A,B,P,N,t)?FVector(t,N.Z,1):FVector(-1,0,0);
 unguardexec;
}
static int V134Class(UModel* M,const HBV3_State& S,const float* H)
{
 float p[3],q[4];HBCCD_Hull box;
 V13Pose(S,p,q);if(!M||!hbccd_hull(&box,q,q,H))return -2;
 return hbconvex_pose(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,p,&box,0.05f,NULL);
}
/* V15.4 experimental residual contact pass. The original spring/tyre
 * step still supplies its normal loads. Independent travel state tracks
 * the legacy target, and new contact rows constrain the articulated body.
 * Do not interpret this as a replacement suspension/tyre model. */
static bool V154QueryAt(FV153Query& Q,ULevel* L,AActor* Context,const HBV3_State& S,const HBV3_SuspensionConfig& C,float Length,const FVector& Spec,HBA_Wheel& W){
 float P[3],Rot[4],H[3]={1,1,1};HBCCD_Hull Basis;V13Pose(S,P,Rot);
 if(!hbccd_hull(&Basis,Rot,Rot,H)||Spec.X<=0||Spec.Y<=0)return false;
 FVector F(Basis.axis[0][0],Basis.axis[0][1],Basis.axis[0][2]),R(Basis.axis[1][0],Basis.axis[1][1],Basis.axis[1][2]),U(Basis.axis[2][0],Basis.axis[2][1],Basis.axis[2][2]);
 FVector Axis=(F*C.axis_x_down+R*C.axis_y_down+U*C.axis_z_down).SafeNormalSlow();
 FVector Offset=F*C.attachment_x_m+R*C.attachment_y_m+U*C.attachment_z_m+Axis*Length;
 FVector Center=FVector(P[0],P[1],P[2])+Offset*52.5f;
 FVector Roll=F*appCos(Spec.Z)+R*appSin(Spec.Z);
 W.offset[0]=Offset.X;W.offset[1]=Offset.Y;W.offset[2]=Offset.Z;W.axis[0]=Axis.X;W.axis[1]=Axis.Y;W.axis[2]=Axis.Z;
 Q.Active=true;Q.Center=Center;Q.RadiusUU=Spec.X;
 const float c[3]={Center.X/52.5f,Center.Y/52.5f,Center.Z/52.5f},f[3]={Roll.X,Roll.Y,Roll.Z},u[3]={U.X,U.Y,U.Z};
 if(!hbvol_wheel_spheres(c,f,u,Spec.X/52.5f,Spec.Y/52.5f,Q.Centers,&Q.Radius))return false;
 const float Radius=Max(Spec.X,Spec.Y);Q.Bounds=FBox(Center-FVector(Radius,Radius,Radius),Center+FVector(Radius,Radius,Radius));
 V154Scene(Q,L,Context,NULL);return true;
}
/* A bounded retry from the identical endpoint. Never commit an infeasible
 * velocity candidate merely because the iterative budget was exhausted. */
static INT V162Project(const HBV3_Config& C,HBV3_State& S,HBA_Wheel* W,INT NW,const HBA_Row* Rows,INT NR,FLOAT DT,HBA_Result& Out,HBA_Trace& Trace,INT Passes,INT Split)
{
 HBV3_State Start=S;HBA_Wheel Before[6];appMemcpy(Before,W,NW*sizeof(*W));
 if(!hba_solve_endpoint_trace_limit(&C,&S,W,NW,Rows,NR,DT,&Out,&Trace,Passes,Split))return -1;
 if(Trace.residualFinal<=.02f)return 1;
 if(Passes<128){
  S=Start;appMemcpy(W,Before,NW*sizeof(*W));
  if(!hba_solve_endpoint_trace_limit(&C,&S,W,NW,Rows,NR,DT,&Out,&Trace,128,Split))return -1;
  if(Trace.residualFinal<=.02f)return 1;
 }
 S=Start;appMemcpy(W,Before,NW*sizeof(*W));return 0;
}
void AHBVehicleBridge3D::execV154ActiveStep(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV154ActiveStep);
 P_GET_OBJECT(AActor,Context);P_GET_FLOAT(DT);P_GET_INT(WheelCount);P_GET_ARRAY_REF(TArray<FVector>,Specs);P_GET_ARRAY_REF(TArray<FVector>,Lengths);P_GET_ARRAY_REF(TArray<FVector>,SupportNormals);P_GET_INT(ArchMode);P_FINISH;
 *(FVector*)Result=FVector(-1,0,0);
 FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=Context?Context->GetLevel():NULL;
 if(!R||!L||!Specs||!Lengths||!SupportNormals||SupportNormals->Num()<WheelCount||WheelCount<1||WheelCount>6||Specs->Num()<WheelCount||Lengths->Num()<WheelCount||DT<=0||DT>0.05f)return;
 R->V154Calls++;R->V158Count=0;R->V159ImpulseCount=0;R->V160PGSLast=R->V163Energy=R->V163Balance=FVector(0,0,0);
 HBA_Wheel W[6];HBA_Row Rows[HBA_MAX_ROWS];appMemzero(W,sizeof(W));appMemzero(Rows,sizeof(Rows));INT Count=0;
 const bool Fresh=R->V154WheelCount!=WheelCount;
 HBV3_State S=R->State;float Peak=0;
 for(INT I=0;I<WheelCount;I++){
  const HBV3_SuspensionConfig& C=R->SuspensionConfigs[I];
  if(!R->SuspensionConfigured[I]){R->V154Rejected++;return;}
  HBA_Wheel& T=W[I];const bool Arch=(*Lengths)(I).Z>0;T.min_q=Arch?Clamp((*Lengths)(I).Z/52.5f,0.f,C.rest_length_m):C.min_length_m;T.max_q=C.max_length_m;
  // Initial unsprung-mass estimate: 12% of vehicle mass in aggregate.
  T.mass=0.12f*R->Config.mass_kg/WheelCount;
  const float Target=Clamp((*Lengths)(I).X/52.5f,T.min_q,T.max_q);
  const bool Supported=(*Lengths)(I).Y>0.5f;
  const FVector Ground=(*SupportNormals)(I).SafeNormalSlow();
  T.q=Fresh?Target:Clamp(R->V154Q[I],T.min_q,T.max_q);
  T.qd=Fresh?0.f:R->V154Qd[I];
  // A bounded damped tracking servo, NOT a new Hooke-force suspension.
  if(Arch){
   float Raw=(*Lengths)(I).X/52.5f;
   if(Supported&&Raw<T.min_q){R->V155StopSamples++;R->V155BelowUU=Max(R->V155BelowUU,(T.min_q-Raw)*52.5f);}
   INT P=hba_jounce_predict(T.q,T.qd,Target,T.min_q,T.max_q,DT,Supported,&T.q,&T.qd);
   if(P<0){R->V154Rejected++;return;}
  }else{
  const float Acc=Clamp((Target-T.q)*160.f-T.qd*24.f,-80.f,80.f);
  T.qd=Clamp(T.qd+Acc*DT,-3.f,3.f);
  T.q=Clamp(T.q+T.qd*DT,T.min_q,T.max_q);
  // The legacy suspension is still the primary support constraint. Do
  // not let the experimental wheel extend past its already measured
  // support depth, and do not manufacture a duplicate ground impulse.
  if(Supported&&T.q>Target){T.q=Target;T.qd=Min(0.f,T.qd);}
  }
  FV153Query Q;Q.Runtime=R;Q.V159Support=Supported?Ground:FVector(0,0,0);if(!V154QueryAt(Q,L,Context,S,C,T.q,(*Specs)(I),T)){R->V154Rejected++;return;}
  if(Supported){
   float Compression=0;
   for(INT J=0;J<Q.ManifoldCount;J++){
    const HBV3_Contact& V=Q.Manifold[J].solver;
    const FVector N(V.nx,V.ny,V.nz);
    const float A=-(V.nx*T.axis[0]+V.ny*T.axis[1]+V.nz*T.axis[2]);
    if((N|Ground)>0.8f&&A>0.35f)Compression=Max(Compression,Max(0.f,V.penetration_m-0.01f)/A);
   }
   if(Compression>0.001f&&T.q>T.min_q+0.001f){
    T.q=Max(T.min_q,T.q-Min(Compression,0.045f));T.qd=Min(0.f,T.qd);
    Q=FV153Query();Q.Runtime=R;Q.V159Support=Supported?Ground:FVector(0,0,0);if(!V154QueryAt(Q,L,Context,S,C,T.q,(*Specs)(I),T)){R->V154Rejected++;return;}
   }
  }
  R->V154Uncertain+=Q.Unknown+Q.Backfaces;
  for(INT J=0;J<Q.ManifoldCount;J++){
   const HBV3_Contact& V=Q.Manifold[J].solver;
   // Do not add a duplicate normal load for shallow supporting contacts.
   // Deeper and lateral contacts remain eligible.
   const FVector N(V.nx,V.ny,V.nz);
   const float Alignment=-(V.nx*T.axis[0]+V.ny*T.axis[1]+V.nz*T.axis[2]);
   if(V.penetration_m<0.015f)continue;
   const bool AtArch=Arch&&ArchMode<4&&T.q<=T.min_q+0.002f&&V.penetration_m>=(ArchMode==3?0.05f:0.015f);
   const bool SupportFace=Supported&&((N|Ground)>0.75f||Alignment>0.85f);
   if(SupportFace&&!AtArch)continue;
   // For this hybrid, preserve primary suspension loading. Restrict
   // lateral impulses on a supported wheel to strongly lateral normals.
   if(Supported&&Alignment>0.45f&&!AtArch)continue;
   if(Count>=HBA_MAX_ROWS)break;
   HBA_Row& Row=Rows[Count++];Row.point[0]=V.point_x_m;Row.point[1]=V.point_y_m;Row.point[2]=V.point_z_m;
    Row.normal[0]=N.X;Row.normal[1]=N.Y;Row.normal[2]=N.Z;
    const INT Sphere=Q.Manifold[J].sphere;
    if(!Fresh&&Sphere>=0&&Sphere<9){
     float D=(*Specs)(I).Z-R->V154Steer[I];
     while(D>PI)D-=2*PI;while(D< -PI)D+=2*PI;
     if(!hba_steer_velocity(&S,&T,Q.Centers[Sphere],D/DT,Row.kinematic)){R->V154Rejected++;return;}
    }
   Row.depth=(ArchMode==3&&AtArch&&Supported)?Min(V.penetration_m,0.04f):V.penetration_m;Row.wheel=I;Peak=Max(Peak,V.penetration_m);if(AtArch)R->V155StopRows++;
   if(R->V158Record && R->V158Count<24){
    const HBVolContact& H=Q.Manifold[J];
    INT K=4*R->V158Count++;
    R->V158Data[K]=FVector(V.point_x_m*52.5f,V.point_y_m*52.5f,V.point_z_m*52.5f);
    R->V158Data[K+1]=N;
    R->V158Data[K+2]=FVector(I,H.geometry,H.primitive);
    R->V158Data[K+3]=FVector(H.sphere,V.penetration_m*52.5f,Row.depth*52.5f);
   }
  }
 }
 HBA_Result Out;
 if(Count>0||hba_endpoint_stop_needed(W,WheelCount)){
   HBA_Wheel BeforeSplit[6];appMemcpy(BeforeSplit,W,sizeof(W));
  HBA_Trace Trace;
  const bool Audit=true; // Always evaluate the acceptance residual.
  const INT Passes=Clamp(R->V160PassLimit,16,128);
   INT Project=V162Project(R->Config,S,W,WheelCount,Rows,Count,DT,Out,Trace,Passes,1);
   if(Project<=0){
    R->V154Rejected++;
    if(Project==0){R->V160PGSCalls++;R->V160PGSBad++;R->V160PGSPeak=Max(R->V160PGSPeak,Trace.residualFinal);R->V160PGSLast=FVector(Trace.residual16,Trace.residualFinal,Trace.passes);*(FVector*)Result=FVector(-2,Trace.residualFinal,Trace.passes);}
    return;
   }
   const float H[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
   const INT Before=V134Class(L->Model,R->State,H),After=V134Class(L->Model,S,H);
   if(Before<0||After<0||(Before==0&&After!=0)||(Before==1&&After==2)){
    // Reject the whole split transaction; re-project velocity at the original endpoint.
    S=R->State;appMemcpy(W,BeforeSplit,sizeof(W));
    Project=V162Project(R->Config,S,W,WheelCount,Rows,Count,DT,Out,Trace,Passes,0);
   if(Project<=0){
    R->V154Rejected++;
    if(Project==0){R->V160PGSCalls++;R->V160PGSBad++;R->V160PGSPeak=Max(R->V160PGSPeak,Trace.residualFinal);R->V160PGSLast=FVector(Trace.residual16,Trace.residualFinal,Trace.passes);*(FVector*)Result=FVector(-2,Trace.residualFinal,Trace.passes);}
    return;
   }
    R->V154Rejected++;
   }
  if(Audit){
   R->V160PGSCalls++;if(Trace.residualFinal>.02f)R->V160PGSBad++;
   R->V160PGSPeak=Max(R->V160PGSPeak,Trace.residualFinal);R->V160SplitPeak=Max(R->V160SplitPeak,Trace.splitResidual);
   R->V160PGSLast=FVector(Trace.residual16,Trace.residualFinal,Trace.passes);
   R->V163Energy=FVector(Trace.kineticBefore,Trace.kineticAfter,Trace.impulseWork);
   R->V163Balance=FVector(Trace.energyError,Trace.linearError,Trace.angularError);
  }
  if(R->V158Record){
   R->V159ImpulseCount=Trace.count;
   for(INT I=0;I<Trace.count;I++){
    const HBA_TraceRow& T=Trace.rows[I];INT K=I*8;
    R->V159ImpulseData[K]=FVector(I,T.wheel,T.kind);
    R->V159ImpulseData[K+1]=FVector(T.k,1.f/T.k,T.lambda);
    R->V159ImpulseData[K+2]=FVector(T.jv_before,T.jv_after,T.split);
    for(INT J=0;J<4;J++)R->V159ImpulseData[K+3+J]=FVector(T.j[J*3],T.j[J*3+1],T.j[J*3+2]);
    R->V159ImpulseData[K+7]=FVector(T.j[0],T.j[1],T.j[2])*T.lambda;
    R->V163Targets[I]=FVector(T.target,T.enabled,T.jv_after-T.target);
   }
  }
  R->V154Rows+=Count;R->V154Impulses+=Out.impulses;R->V154Split+=Out.position_rows;
  R->State=S;appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
  R->Telemetry.speed_mps=appSqrt(S.vel_x_mps*S.vel_x_mps+S.vel_y_mps*S.vel_y_mps+S.vel_z_mps*S.vel_z_mps);
  R->Telemetry.angular_speed_radps=appSqrt(S.ang_x_radps*S.ang_x_radps+S.ang_y_radps*S.ang_y_radps+S.ang_z_radps*S.ang_z_radps);
  SyncOutputs3D(this);
 }
 for(INT I=0;I<WheelCount;I++){R->V154Q[I]=W[I].q;R->V154Qd[I]=W[I].qd;R->V154Steer[I]=(*Specs)(I).Z;(*Lengths)(I).X=W[I].q*52.5f;}
 R->V154WheelCount=WheelCount;
 *(FVector*)Result=FVector(Count,Peak*52.5f,Count?Out.impulses:0);
 unguardexec;
}
/* A strict finite-cylinder overlap between clear endpoints may trigger
 * a bounded rewind; unknown intervals never become manufactured hits.
 * This handles BSP transient tunnelling only. It is not exact TOI. */
static void V154LocalWheel(const HBV3_SuspensionConfig& C,float Q,float* P){
 P[0]=(C.attachment_x_m+C.axis_x_down*Q)*52.5f;
 P[1]=(C.attachment_y_m+C.axis_y_down*Q)*52.5f;
 P[2]=(C.attachment_z_m+C.axis_z_down*Q)*52.5f;
}
static INT V154WheelClass(UModel* M,const HBV3_State& S,const HBV3_SuspensionConfig& C,float Q,const FVector& Spec,bool Inner){
 float P[3],Rot[4],Local[3],H[3]={Spec.X,Spec.Y,Spec.X};HBCCD_Hull Box;V13Pose(S,P,Rot);
 if(!hbccd_hull(&Box,Rot,Rot,H))return -2;
 V154LocalWheel(C,Q,Local);
 for(INT I=0;I<3;I++)for(INT J=0;J<3;J++)P[I]+=Local[J]*Box.axis[J][I];
 const float CS=appCos(Spec.Z),SN=appSin(Spec.Z);
 for(INT I=0;I<3;I++){float X=Box.axis[0][I],Y=Box.axis[1][I];Box.axis[0][I]=CS*X+SN*Y;Box.axis[1][I]=CS*Y-SN*X;}
 return hbconvex_tire(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,P,&Box,0.05f,Inner?1:0,NULL);
}
static FVector V154SpecAt(const FVector& Spec,float Previous,float T){return FVector(Spec.X,Spec.Y,Previous+T*(Spec.Z-Previous));}
void AHBVehicleBridge3D::execV154WheelCCD(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV154WheelCCD);
 P_GET_OBJECT(AActor,Context);P_GET_FLOAT(DT);P_GET_INT(WheelCount);P_GET_ARRAY_REF(TArray<FVector>,Specs);P_GET_ARRAY_REF(TArray<FVector>,Lengths);P_FINISH;
 *(FVector*)Result=FVector(0,0,0);
 FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=Context?Context->GetLevel():NULL;UModel* M=L?L->Model:NULL;
 if(!R||!M||!Specs||!Lengths||WheelCount<1||WheelCount>6||R->V154WheelCount!=WheelCount||!R->V13HasPrevious||Specs->Num()<WheelCount||Lengths->Num()<WheelCount||DT<=0||DT>0.05f)return;
 const HBV3_State A=R->V13PreviousState,B=R->State;float Target[6],Best=2.f;INT Wheel=-1;
 const float H[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
 if(V134Class(M,A,H)!=0||V134Class(M,B,H)!=0)return;
 for(INT I=0;I<WheelCount;I++){
  const HBV3_SuspensionConfig& C=R->SuspensionConfigs[I];
  if(!R->SuspensionConfigured[I])return;
  const bool Arch=(*Lengths)(I).Z>0;
  const float MinQ=Arch?Clamp((*Lengths)(I).Z/52.5f,0.f,C.rest_length_m):C.min_length_m;
  Target[I]=Clamp((*Lengths)(I).X/52.5f,MinQ,C.max_length_m);
  if(Arch){float Rate;INT Res=hba_jounce_predict(R->V154Q[I],R->V154Qd[I],Target[I],MinQ,C.max_length_m,DT,(*Lengths)(I).Y>0.5f,&Target[I],&Rate);if(Res<0)return;continue;}
  // Match the independent travel predictor used by the endpoint pass.
  const float Acc=Clamp((Target[I]-R->V154Q[I])*160.f-R->V154Qd[I]*24.f,-80.f,80.f);
  const float Rate=Clamp(R->V154Qd[I]+Acc*DT,-3.f,3.f);
  float NewQ=Clamp(R->V154Q[I]+Rate*DT,C.min_length_m,C.max_length_m);
  if((*Lengths)(I).Y>0.5f)NewQ=Min(NewQ,Target[I]);Target[I]=NewQ;
 }
 for(INT I=0;I<WheelCount;I++){
  const HBV3_SuspensionConfig& C=R->SuspensionConfigs[I];const FVector Spec=(*Specs)(I),OldSpec=V154SpecAt(Spec,R->V154Steer[I],0.f);
  // Ordinary contacts at either endpoint belong to the contact solver.
  // This guard is for a confirmed interior crossing with clear ends.
  if(V154WheelClass(M,A,C,R->V154Q[I],OldSpec,false)!=0||V154WheelClass(M,B,C,Target[I],Spec,false)!=0)continue;
  float X[3],Y[3];V154LocalWheel(C,R->V154Q[I],X);V154LocalWheel(C,Target[I],Y);int Calls=0,Unknown=0;
  R->V154WheelCCDChecks++;
  float T=hbwheel_sweep(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,&A,&B,X,Y,Spec.X,Spec.Y,OldSpec.Z,Spec.Z,24,&Calls,&Unknown);
  if(Unknown||T< -1.f)R->V154WheelCCDUnknown++;
  if(T>0.f&&T<1.f&&T<Best){Best=T;Wheel=I;}
 }
 if(Wheel<0)return;
 const HBV3_SuspensionConfig& C=R->SuspensionConfigs[Wheel];const FVector Spec=(*Specs)(Wheel);
 HBV3_State Mid;HBA_Wheel Temp;appMemzero(&Temp,sizeof(Temp));FV153Query Q;Q.Runtime=R;
 if(!hbvc_pose(&A,&B,Best,&Mid)||!V154QueryAt(Q,L,Context,Mid,C,R->V154Q[Wheel]+Best*(Target[Wheel]-R->V154Q[Wheel]),V154SpecAt(Spec,R->V154Steer[Wheel],Best),Temp)){R->V154WheelCCDUnknown++;return;}
 HBA_Row Rows[4];appMemzero(Rows,sizeof(Rows));INT NR=0;
 for(INT I=0;I<Q.ManifoldCount;I++){
  const HBVolContact& V=Q.Manifold[I];if(V.geometry!=HBVOL_BSP)continue;
  HBA_Row& Row=Rows[NR++];Row.point[0]=V.solver.point_x_m;Row.point[1]=V.solver.point_y_m;Row.point[2]=V.solver.point_z_m;
  Row.normal[0]=V.solver.nx;Row.normal[1]=V.solver.ny;Row.normal[2]=V.solver.nz;Row.wheel=Wheel;
  if(V.sphere>=0&&V.sphere<9){
   float D=Spec.Z-R->V154Steer[Wheel];while(D>PI)D-=2*PI;while(D< -PI)D+=2*PI;
   if(!hba_steer_velocity(&Mid,&Temp,Q.Centers[V.sphere],D/DT,Row.kinematic))return;
  }
 }
 if(!NR){R->V154WheelCCDUnknown++;return;}
 // Bisect toward the known clear start using enclosing tire prism.
 float Lo=0,Hi=Best;HBV3_State Safe;
 for(INT I=0;I<12;I++){
  float T=(Lo+Hi)*0.5f;if(!hbvc_pose(&A,&B,T,&Mid))return;
  INT K=V154WheelClass(M,Mid,C,R->V154Q[Wheel]+T*(Target[Wheel]-R->V154Q[Wheel]),V154SpecAt(Spec,R->V154Steer[Wheel],T),false);
  if(K==0)Lo=T;else Hi=T;
 }
 if(!hbvc_pose(&A,&B,Lo,&Safe)||V134Class(M,Safe,H)!=0){R->V154WheelCCDUnknown++;return;}
 HBA_Wheel W[6];appMemzero(W,sizeof(W));
 for(INT I=0;I<WheelCount;I++){
  const HBV3_SuspensionConfig& D=R->SuspensionConfigs[I];
  W[I].mass=0.12f*R->Config.mass_kg/WheelCount;W[I].min_q=(*Lengths)(I).Z>0?Clamp((*Lengths)(I).Z/52.5f,0.f,D.rest_length_m):D.min_length_m;W[I].max_q=D.max_length_m;W[I].q=R->V154Q[I]+Lo*(Target[I]-R->V154Q[I]);W[I].qd=R->V154Qd[I];
  FV153Query Query;Query.Runtime=R;if(!V154QueryAt(Query,L,Context,Safe,D,W[I].q,V154SpecAt((*Specs)(I),R->V154Steer[I],Lo),W[I]))return;
 }
 HBA_Result Out;if(!hba_solve(&R->Config,&Safe,W,WheelCount,Rows,NR,DT,&Out)||Out.impulses==0||V134Class(M,Safe,H)!=0){R->V154WheelCCDUnknown++;return;}
 R->State=Safe;for(INT I=0;I<WheelCount;I++){R->V154Q[I]=W[I].q;R->V154Qd[I]=W[I].qd;}
 appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));R->V154WheelCCDHits++;
 R->Telemetry.speed_mps=appSqrt(Safe.vel_x_mps*Safe.vel_x_mps+Safe.vel_y_mps*Safe.vel_y_mps+Safe.vel_z_mps*Safe.vel_z_mps);
 R->Telemetry.angular_speed_radps=appSqrt(Safe.ang_x_radps*Safe.ang_x_radps+Safe.ang_y_radps*Safe.ang_y_radps+Safe.ang_z_radps*Safe.ang_z_radps);
 SyncOutputs3D(this);*(FVector*)Result=FVector(1,Lo,Wheel);
 unguardexec;
}
void AHBVehicleBridge3D::execV154SpatialEnable(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV154SpatialEnable);
 P_GET_UBOOL(Enable);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);
 if(R)R->V154SpatialDisabled=!Enable;
 unguardexec;
}
void AHBVehicleBridge3D::execV158RecordRows(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV158RecordRows);
 P_GET_UBOOL(Enable);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);
 if(R){R->V158Record=Enable;R->V158Count=0;R->V159Legacy.count=0;R->V159ImpulseCount=0;}
 unguardexec;
}
// Return finite exposed BSP face closest to the reported contact point;
// feature IDs from script are not node IDs. This is diagnostic only.
static FVector V160Face(UModel* M,const FVector& P,const FVector& Normal){
 INT Pick=-1;float Best=-2.f,Dist=0;
 if(!M)return FVector(-1,0,0);
 for(INT I=0;I<M->Nodes.Num();I++){
  const FBspNode& D=M->Nodes(I);FVector PN(D.Plane.X,D.Plane.Y,D.Plane.Z);
  float H=(PN|P)-D.Plane.W;if(Abs(H)>2.f)continue;
  FVector V[FBspNode::MAX_FINAL_VERTICES],N,Mid;FBox B(0);INT Count;
  if(!V159Polygon(M,I,V,Count,N,Mid,B))continue;
  FVector Q=P-N*H;bool Inside=true;
  for(INT J=0;J<Count;J++){
   FVector A=V[J],E=V[(J+1)%Count]-A;float L=E.Size();if(L<.0001f)continue;
   FVector In=(N^E)/L;if(((Mid-A)|In)<0)In=-In;
   if(((Q-A)|In)<-.15f){Inside=false;break;}
  }
  if(!Inside||!V159Exposed(M,Q,Mid,N))continue;
  float Dot=N|Normal;if(Dot>Best){Best=Dot;Pick=I;Dist=Abs(H);}
 }
 return FVector(Pick,Best,Dist);
}
void AHBVehicleBridge3D::execV160Face(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160Face);
 P_GET_OBJECT(AActor,Context);P_GET_VECTOR(Point);P_GET_VECTOR(Normal);P_FINISH;
 ULevel* L=Context?Context->GetLevel():NULL;FHBV3Runtime* R=GetRuntime3D(this);
 FVector V=V160Face(L?L->Model:NULL,Point,Normal.SafeNormalSlow());
 if(R){if(V.X>=0&&V.Y>.98f)R->V160FaceValid++;else R->V160FaceUnknown++;}
 *(FVector*)Result=V;unguardexec;
}
// Read-only active detector fixture; same runtime geometry path, one sphere.
void AHBVehicleBridge3D::execV160ProbeGeometry(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160ProbeGeometry);
 P_GET_OBJECT(AActor,Context);P_GET_OBJECT(AActor,Owner);P_GET_VECTOR(Center);P_GET_VECTOR(Ground);P_GET_FLOAT(RadiusUU);P_GET_UBOOL(Enable);P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 *(INT*)Result=-1;FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=Context?Context->GetLevel():NULL;
 if(!Data||!R||!L||!Owner||!(RadiusUU>0&&RadiusUU<=100))return;
 FV153Query Q;Q.Active=true;Q.Runtime=R;Q.Center=Center;Q.RadiusUU=RadiusUU;Q.Radius=RadiusUU/52.5f;Q.V159Support=Ground.SafeNormalSlow();
 Q.Bounds=FBox(Center-FVector(RadiusUU,RadiusUU,RadiusUU),Center+FVector(RadiusUU,RadiusUU,RadiusUU));
 for(INT I=0;I<9;I++){Q.Centers[I][0]=Center.X/52.5f;Q.Centers[I][1]=Center.Y/52.5f;Q.Centers[I][2]=Center.Z/52.5f;}
 UBOOL Saved=R->V160Enabled;R->V160Enabled=Enable;V154Scene(Q,L,Context,Owner);R->V160Enabled=Saved;
 Data->SetSize(Q.ManifoldCount*3);
 for(INT I=0;I<Q.ManifoldCount;I++){
  const HBVolContact& H=Q.Manifold[I];const HBV3_Contact& V=H.solver;
  (*Data)(3*I)=FVector(V.nx,V.ny,V.nz);(*Data)(3*I+1)=FVector(V.point_x_m,V.point_y_m,V.point_z_m)*52.5f;
  (*Data)(3*I+2)=FVector(H.primitive,V.penetration_m*52.5f,H.geometry);
 }
 *(INT*)Result=Q.ManifoldCount;unguardexec;
}
// Isolated legacy-contact replay, no tyre or suspension force history.
// Use local copy and never mutate the runtime state.
void AHBVehicleBridge3D::execV160LegacyReplay(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160LegacyReplay);
 P_GET_VECTOR(Point);P_GET_VECTOR(Normal);P_GET_FLOAT(DepthUU);P_GET_FLOAT(Mu);P_GET_INT(Feature);P_FINISH;
 *(FVector*)Result=FVector(-1,0,0);
 FHBV3Runtime* R=GetRuntime3D(this);if(!R||DepthUU<0||DepthUU>100||Mu<0||Mu>2)return;
 HBV3_State S=R->State;HBV3_Contact C;appMemzero(&C,sizeof(C));
 C.point_x_m=Point.X/52.5f;C.point_y_m=Point.Y/52.5f;C.point_z_m=Point.Z/52.5f;
 C.nx=Normal.X;C.ny=Normal.Y;C.nz=Normal.Z;C.penetration_m=DepthUU/52.5f;C.friction=Mu;C.feature_id=Feature;
 FVector V(S.vel_x_mps,S.vel_y_mps,S.vel_z_mps);float Pre=V.Size();
 HBV3_Telemetry T;HBV3_LegacyTrace Trace;
 if(!hb3_step_external_cached_trace(NULL,&R->Config,&S,&C,1,1.f/60,&T,hb3_v(0,0,0),hb3_v(0,0,0),&Trace))return;
 V=FVector(S.vel_x_mps,S.vel_y_mps,S.vel_z_mps);
 *(FVector*)Result=FVector(Pre,V.Size(),Trace.count?Trace.rows[0].lambda:0.f);unguardexec;
}
void AHBVehicleBridge3D::execV160SetPassLimit(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160SetPassLimit);P_GET_INT(Passes);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);if(R)R->V160PassLimit=Clamp(Passes,16,128);unguardexec;
}
void AHBVehicleBridge3D::execV160Enable(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160Enable);P_GET_UBOOL(Enable);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);if(R)R->V160Enabled=Enable;unguardexec;
}
void AHBVehicleBridge3D::execV160Stats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160Stats);P_GET_INT(Kind);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);FVector V(0,0,0);
 if(R){if(Kind==0)V=FVector(R->V160Class[1],R->V160Class[2],R->V160Class[3]);else if(Kind==1)V=FVector(R->V160Class[4],R->V160Class[5],R->V160Class[6]);else if(Kind==2)V=FVector(R->V160TerrainWeld,R->V160MeshWeld,R->V160FaceUnknown);else if(Kind==3)V=FVector(R->V160PGSCalls,R->V160PGSBad,R->V160PGSPeak);else if(Kind==4)V=R->V160PGSLast;else if(Kind==6)V=R->V163Energy;else if(Kind==7)V=R->V163Balance;else V=FVector(R->V160SplitPeak,R->V160FaceValid,R->V160FaceUnknown);}
 *(FVector*)Result=V;unguardexec;
}
void AHBVehicleBridge3D::execV160InspectTriangle(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV160InspectTriangle);
 P_GET_OBJECT(AActor,Owner);P_GET_INT(Node);P_GET_VECTOR(Point);P_GET_VECTOR(Radial);P_FINISH;
 *(FVector*)Result=FVector(-1,0,0);
 if(!Owner||!Owner->IsA(ATerrainInfo::StaticClass()))return;
 UTerrainMesh* T=((ATerrainInfo*)Owner)->TerrainPrimitive;if(!T)return;
 FCollisionModel* M=T->RealCollision.Collision;
 FVector V[3],N,W;INT Other=-1;if(!V160TriData(M,Owner,HBVOL_TERRAIN,Node,V,N))return;
 W=N;INT Class=V160TriangleClass(M,Owner,HBVOL_TERRAIN,Node,Point,Radial,NULL,W,Other);
 debugf(TEXT("V160_TRI node=%d neighbor=%d class=%d face=(%f,%f,%f) weld=(%f,%f,%f) dot=%f"),Node,Other,Class,N.X,N.Y,N.Z,W.X,W.Y,W.Z,W|Radial);
 *(FVector*)Result=FVector(Class,Other,W|Radial);unguardexec;
}
void AHBVehicleBridge3D::execV159Enable(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159Enable);P_GET_UBOOL(Enable);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);if(R)R->V159Enabled=Enable;unguardexec;
}
void AHBVehicleBridge3D::execV159Stats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159Stats);P_GET_INT(Kind);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);FVector V(0,0,0);
 if(R){if(Kind==0)V=FVector(R->V159Class[1],R->V159Class[2],R->V159Class[3]);else if(Kind==1)V=FVector(R->V159Class[4],R->V159Class[5],R->V159Class[6]);else V=FVector(R->V159Welded,R->V159Removed,R->V159Class[0]);}
 *(FVector*)Result=V;unguardexec;
}
// Fixture seeding: independent travel and estimated history, not a savegame restore.
void AHBVehicleBridge3D::execV159Seed(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159Seed);P_GET_INT(Count);P_GET_ARRAY_REF(TArray<FVector>,History);P_FINISH;*(UBOOL*)Result=0;
 FHBV3Runtime* R=GetRuntime3D(this);if(!R||!History||Count<1||Count>6||History->Num()<Count)return;
 for(INT I=0;I<Count;I++){FVector V=(*History)(I);if(!(V.X>=0&&V.X<=100&&Abs(V.Y)<=3&&Abs(V.Z)<=2))return;}
 for(INT I=0;I<Count;I++){FVector V=(*History)(I);R->V154Q[I]=V.X/52.5f;R->V154Qd[I]=V.Y;R->V154Steer[I]=V.Z;}
 R->V154WheelCount=Count;*(UBOOL*)Result=1;unguardexec;
}
void AHBVehicleBridge3D::execV159ProbeSphere(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159ProbeSphere);
 P_GET_OBJECT(AActor,Context);P_GET_VECTOR(Center);P_GET_FLOAT(RadiusUU);P_GET_UBOOL(Enable);P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 *(INT*)Result=-1;FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=Context?Context->GetLevel():NULL;
 if(!Data||!R||!L||!L->Model||!(RadiusUU>0&&RadiusUU<=100))return;
 FV153Query Q;Q.Active=true;Q.Runtime=R;Q.Center=Center;Q.RadiusUU=RadiusUU;Q.Radius=RadiusUU/52.5f;
 Q.Bounds=FBox(Center-FVector(RadiusUU,RadiusUU,RadiusUU),Center+FVector(RadiusUU,RadiusUU,RadiusUU));
 for(INT I=0;I<9;I++){Q.Centers[I][0]=Center.X/52.5f;Q.Centers[I][1]=Center.Y/52.5f;Q.Centers[I][2]=Center.Z/52.5f;}
 UBOOL Saved=R->V159Enabled;R->V159Enabled=Enable;V153BSP(Q,L->Model,NULL,HBVOL_BSP);R->V159Enabled=Saved;
 Data->SetSize(Q.ManifoldCount*3);
 for(INT I=0;I<Q.ManifoldCount;I++){
  const HBVolContact& H=Q.Manifold[I];const HBV3_Contact& V=H.solver;
  (*Data)(3*I)=FVector(V.nx,V.ny,V.nz);(*Data)(3*I+1)=FVector(V.point_x_m,V.point_y_m,V.point_z_m)*52.5f;
  (*Data)(3*I+2)=FVector(H.primitive,V.penetration_m*52.5f,H.sphere);
 }
 *(INT*)Result=Q.ManifoldCount;unguardexec;
}
void AHBVehicleBridge3D::execV159Inspect(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159Inspect);
 P_GET_OBJECT(AActor,Context);P_GET_INT(Node);P_GET_VECTOR(Point);P_GET_VECTOR(Radial);P_GET_FLOAT(DistanceUU);P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 *(INT*)Result=0;ULevel* L=Context?Context->GetLevel():NULL;UModel* M=L?L->Model:NULL;
 if(!Data||!M||Node<0||Node>=M->Nodes.Num())return;
 const FBspNode& D=M->Nodes(Node);if(D.NumVertices<3||D.iVertPool<0||D.iVertPool+D.NumVertices>M->Verts.Num())return;
 FVector N(D.Plane.X,D.Plane.Y,D.Plane.Z);N=N.SafeNormalSlow();
 FVector Center=Point+Radial*DistanceUU;
 float H=(Center|N)-D.Plane.W;FVector Proj=Center-N*H;
 FVector T=(Proj-Point).SafeNormalSlow();
 Data->SetSize(10+D.NumVertices);
 (*Data)(0)=N;(*Data)(1)=FVector(D.Plane.W,H,D.iSurf);(*Data)(2)=Center;(*Data)(3)=Proj;
 (*Data)(4)=FVector(V133Point(M,Proj+N*.5f),V133Point(M,Proj-N*.5f),V133Point(M,Proj));
 (*Data)(5)=FVector(V133Point(M,Point+Radial*.5f),V133Point(M,Point-Radial*.5f),V133Point(M,Center));
 (*Data)(6)=FVector(V133Point(M,Point+T*1.f+N*.5f),V133Point(M,Point+T*1.f-N*.5f),V133Point(M,Point+T*1.f));
 (*Data)(7)=FVector(V133Point(M,Point-T*1.f+N*.5f),V133Point(M,Point-T*1.f-N*.5f),V133Point(M,Point-T*1.f));
 (*Data)(8)=FVector((Radial|N),D.NumVertices,D.NodeFlags);FVector Weld=N;INT Class=V159Classify(M,Node,Point,Radial,NULL,Weld);(*Data)(9)=Weld*float(Class);
 for(INT I=0;I<D.NumVertices;I++){INT V=M->Verts(D.iVertPool+I).pVertex;if(V<0||V>=M->Points.Num())return;(*Data)(10+I)=M->Points(V);}
 // Inspect all nearby finite polygon edges, including split/T-junction edges.
 for(INT I=0;I<M->Nodes.Num();I++){
  if(I==Node)continue;const FBspNode& B=M->Nodes(I);
  if(B.NumVertices<3||B.NumVertices>FBspNode::MAX_FINAL_VERTICES||B.iVertPool<0||B.iVertPool+B.NumVertices>M->Verts.Num()||B.iSurf<0||B.iSurf>=M->Surfs.Num()||(M->Surfs(B.iSurf).PolyFlags&PF_NotSolid))continue;
  FVector K(B.Plane.X,B.Plane.Y,B.Plane.Z);
  if(Abs((K|Point)-B.Plane.W)>0.3f)continue;
  FVector Vert[FBspNode::MAX_FINAL_VERTICES],Mid(0,0,0);bool Good=true;
  for(INT J=0;J<B.NumVertices;J++){INT V=M->Verts(B.iVertPool+J).pVertex;if(V<0||V>=M->Points.Num()){Good=false;break;}Vert[J]=M->Points(V);Mid+=Vert[J];}
  if(!Good)continue;Mid=Mid/B.NumVertices;
  float MinD=1e9f;
  for(INT J=0;J<B.NumVertices;J++){FVector A=Vert[J],E=Vert[(J+1)%B.NumVertices]-A;float D=E|E;if(D<0.0001f)continue;float T=Clamp(((Point-A)|E)/D,0.f,1.f);MinD=Min(MinD,(Point-A-E*T).Size());}
  if(MinD>0.3f)continue;
  FVector C=Point*.98f+Mid*.02f;C-=K*((K|C)-B.Plane.W);
  Data->AddItem(FVector(I,B.iSurf,MinD));Data->AddItem(K);
  Data->AddItem(FVector(V133Point(M,C+K*.5f),V133Point(M,C-K*.5f),(K|N)));
 }
 *(INT*)Result=Data->Num();
 unguardexec;
}
void AHBVehicleBridge3D::execV159ReadLegacy(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159ReadLegacy);P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);*(INT*)Result=0;
 if(R&&Data){INT N=R->V159Legacy.count;if(N<0||N>HBV3_MAX_CONTACTS)return;Data->SetSize(N*8);
  for(INT I=0;I<N;I++){
   const HBV3_LegacyTraceRow& T=R->V159Legacy.rows[I];INT K=I*8;
   (*Data)(K)=FVector(I,T.feature,T.warm_lambda);(*Data)(K+1)=FVector(T.k,T.k>1e-8f?1.f/T.k:0.f,T.lambda);
   (*Data)(K+2)=FVector(T.vn_before,T.vn_after,T.target);
   (*Data)(K+3)=FVector(T.normal[0],T.normal[1],T.normal[2]);
   (*Data)(K+4)=FVector(T.angular_j[0],T.angular_j[1],T.angular_j[2]);
   (*Data)(K+5)=FVector(T.tangent_impulse[0],T.tangent_impulse[1],T.tangent_impulse[2]);
   (*Data)(K+6)=(*Data)(K+3)*T.lambda+(*Data)(K+5);
   (*Data)(K+7)=FVector(T.point[0],T.point[1],T.point[2])*52.5f;
  }*(INT*)Result=N;
 }
 unguardexec;
}
void AHBVehicleBridge3D::execV159ReadImpulses(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV159ReadImpulses);P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);*(INT*)Result=0;
 if(R&&Data){INT N=R->V159ImpulseCount;if(N<0||N>36)return;Data->SetSize(N*9);for(INT I=0;I<N*8;I++)(*Data)(I)=R->V159ImpulseData[I];for(INT I=0;I<N;I++)(*Data)(N*8+I)=R->V163Targets[I];*(INT*)Result=N;}
 unguardexec;
}
void AHBVehicleBridge3D::execV158ReadRows(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV158ReadRows);
 P_GET_ARRAY_REF(TArray<FVector>,Data);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);*(INT*)Result=0;
 if(R&&Data){INT N=R->V158Count;if(N<0||N>24)return;Data->SetSize(N*4);for(INT I=0;I<N*4;I++)(*Data)(I)=R->V158Data[I];*(INT*)Result=N;}
 unguardexec;
}
void AHBVehicleBridge3D::execV154ActiveStats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV154ActiveStats);
 P_GET_INT(Kind);P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);FVector O(0,0,0);
 if(R){if(Kind==0)O=FVector(R->V154Calls,R->V154Rows,R->V154Impulses);else if(Kind==1)O=FVector(R->V154Split,R->V154Rejected,R->V154Uncertain);else if(Kind==2)O=FVector(R->V154HullFixed,R->V154CCD,0);else if(Kind==3)O=FVector(R->V154BVHBuilds,R->V154BVHQueries,R->V154BVHCandidates);else if(Kind==4)O=FVector(R->V154BVHScanned,0,0);else if(Kind==5)O=FVector(R->V154WheelCCDChecks,R->V154WheelCCDHits,R->V154WheelCCDUnknown);else O=FVector(R->V155StopSamples,R->V155StopRows,R->V155BelowUU);}
 *(FVector*)Result=O;
 unguardexec;
}
static FVector V134SamplePoint(const HBV3_State& S,const float* H,int i)
{
 float p[3],q[4];HBCCD_Hull box;V13Pose(S,p,q);
 if(!hbccd_hull(&box,q,q,H))return FVector(p[0],p[1],p[2]);
 FVector X(p[0],p[1],p[2]);
 for(int j=0;j<3;j++){
  float s=0;
  if(i<8)s=(i&(1<<j))?H[j]:-H[j];
  else if((i-8)/2==j)s=((i-8)&1)?H[j]:-H[j];
  X+=FVector(box.axis[j][0],box.axis[j][1],box.axis[j][2])*s;
 }
 return X;
}
// Deliberately narrow post-step guard: only nonoverlapping start to strict
// overlap with a verified surface chord. No claim of exact rotational TOI.
static FVector V134Guard(UModel* M,FHBV3Runtime* R,bool Apply)
{
 if(!M||!R||!R->V13HasPrevious)return FVector(-2,0,0);
 const HBV3_State A=R->V13PreviousState,B=R->State;
 const float H[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
 int start=V134Class(M,A,H),end=V134Class(M,B,H);
 if(start<0||end<0)return FVector(-2,0,0);
 if(start==2||end!=2)return FVector(0,0,0);
 float best=2,t,T[14];FVector Points[14],Normals[14],P,N;int count=0;
 for(int i=0;i<14;i++){
  if(V133Contact(M,V134SamplePoint(A,H,i),V134SamplePoint(B,H,i),P,N,t)){
   Points[count]=P;Normals[count]=N;T[count]=t;count++;
   if(t<best)best=t;
  }
 }
 if(best>1)return FVector(-1,0,0);
 if(!Apply)return FVector(1,best,0);
 // Find a geometrically valid endpoint on this step. This is bounded
 // rollback to a sampled pose, not a proof of the complete motion prefix.
 float lo=0,hi=1;HBV3_State safe=A,mid=B;
 for(int i=0;i<12;i++){
  float f=(lo+hi)*0.5f;
  if(!hbvc_pose(&A,&B,f,&mid))return FVector(-2,0,0);
  int c=V134Class(M,mid,H);
  if(c<0)return FVector(-2,0,0);
  if(c==2)hi=f;else{lo=f;safe=mid;}
 }
 if(!hbvc_pose(&A,&B,lo,&safe))return FVector(-2,0,0);
 int impulse=0;float lambda[14]={0};
 for(int pass=0;pass<12;pass++)for(int i=0;i<count;i++){
  if(T[i]>best+0.12f)continue;
  const float p[3]={Points[i].X/52.5f,Points[i].Y/52.5f,Points[i].Z/52.5f},n[3]={Normals[i].X,Normals[i].Y,Normals[i].Z};
  int applied=hbvc_project(&R->Config,&safe,p,n,&lambda[i]);
  if(applied<0)return FVector(-2,0,0);
  impulse+=applied;
 }
 int validated=V134Class(M,safe,H);if(impulse==0||(validated!=0&&validated!=1))return FVector(-1,0,0);
 R->State=safe;
 appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
 R->Telemetry.speed_mps=appSqrt(safe.vel_x_mps*safe.vel_x_mps+safe.vel_y_mps*safe.vel_y_mps+safe.vel_z_mps*safe.vel_z_mps);
 R->Telemetry.angular_speed_radps=appSqrt(safe.ang_x_radps*safe.ang_x_radps+safe.ang_y_radps*safe.ang_y_radps+safe.ang_z_radps*safe.ang_z_radps);
 return FVector(2,lo,(FLOAT)impulse);
}
/* Only a verified strict interior overlap may trigger rollback. No claim
 * of continuous TOI, particularly for unresolved intervals. */
void AHBVehicleBridge3D::execV154HullStep(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV154HullStep);
 P_GET_OBJECT(AActor,Context);P_GET_UBOOL(Recover);P_GET_UBOOL(CCD);P_FINISH;
 *(FVector*)Result=FVector(0,0,0);
 FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=Context?Context->GetLevel():NULL;UModel* M=L?L->Model:NULL;
 if(!R||!M||!R->V13HasPrevious)return;
 const float H[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
 const HBV3_State A=R->V13PreviousState,B=R->State;
 const INT Start=V134Class(M,A,H),End=V134Class(M,B,H);
 if(Start<0||End<0){R->V154Uncertain++;return;}
 if(CCD&&Start==0&&End==0){
  float a[3],b[3],q[4],r[4];V13Pose(A,a,q);V13Pose(B,b,r);
  FVector Motion=V132Motion(M,a,b,q,r,H);
  if(Motion.X>0.f&&Motion.X<1.f){
   HBV3_State Mid;
   if(hbvc_pose(&A,&B,Motion.X,&Mid)&&V134Class(M,Mid,H)==2){
    R->State=Mid;FVector G=V134Guard(M,R,true);
    if(G.X==2){R->V154CCD++;SyncOutputs3D(this);*(FVector*)Result=FVector(2,Motion.X,G.Y);return;}
    R->State=B;
   }
  }else if(Motion.X< -1.f)R->V154Uncertain++;
 }
 if(End!=2||!Recover)return;
 // Bounded translation only: never rotate upright or teleport across
 // an unverified obstacle. Select the nearest tested clear endpoint.
 for(INT Step=1;Step<=8;Step++)for(INT Dir=0;Dir<6;Dir++){
  const float Dist=Step*2.f;FVector Delta(0,0,0);float D=(Dir&1)?-Dist:Dist;if(Dir/2==0)Delta.X=D;else if(Dir/2==1)Delta.Y=D;else Delta.Z=D;
  HBV3_State S=B;S.pos_x_m+=Delta.X/52.5f;S.pos_y_m+=Delta.Y/52.5f;S.pos_z_m+=Delta.Z/52.5f;
  if(V134Class(M,S,H)!=0)continue;
  // Verify a physical exit boundary, not just free space nearby.
  FVector P,N;float T;bool Valid=false;
  for(INT I=0;I<14;I++)if(V133Contact(M,V134SamplePoint(S,H,I),V134SamplePoint(B,H,I),P,N,T)&&((N|Delta)>0.1f)){Valid=true;break;}
  if(!Valid)continue;
  const FVector Pos(S.pos_x_m*52.5f,S.pos_y_m*52.5f,S.pos_z_m*52.5f);
  FCheckResult Other(1.f);
  const DWORD Flags=TRACE_Movers|TRACE_Others|TRACE_Blocking|TRACE_Volumes;
  // A bounding box is conservative for other actors, but sufficient
  // to reject potentially unsafe corrective translations.
  float pp[3],qq[4];HBCCD_Hull Box;V13Pose(S,pp,qq);
  if(!hbccd_hull(&Box,qq,qq,H))continue;
  float E[3]={0,0,0};for(INT J=0;J<3;J++)for(INT K=0;K<3;K++)E[J]+=Abs(Box.axis[K][J])*H[K];FVector Ext(E[0],E[1],E[2]);
  if(!L->SinglePointCheck(Other,Pos,Ext,0,Flags,Context))continue;
  float Point[3]={P.X/52.5f,P.Y/52.5f,P.Z/52.5f},Normal[3]={N.X,N.Y,N.Z},Lambda=0;
  if(hbvc_project(&R->Config,&S,Point,Normal,&Lambda)<0)continue;
  R->State=S;appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
  R->Telemetry.speed_mps=appSqrt(S.vel_x_mps*S.vel_x_mps+S.vel_y_mps*S.vel_y_mps+S.vel_z_mps*S.vel_z_mps);
  R->Telemetry.angular_speed_radps=appSqrt(S.ang_x_radps*S.ang_x_radps+S.ang_y_radps*S.ang_y_radps+S.ang_z_radps*S.ang_z_radps);
  R->V154HullFixed++;SyncOutputs3D(this);*(FVector*)Result=FVector(1,Dist,Lambda);return;
 }
 R->V154Uncertain++;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV134Guard(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV134Guard);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_UBOOL(Apply);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);
 FVector Out=V134Guard(V13Model(this),R,Apply!=0);
 if(Out.X==2)SyncOutputs3D(this);
 *(FVector*)Result=Out;
 unguardexec;
}
/* A mover is a separate BSP tree in brush coordinates. Accept only rigid
 * transforms; scaled/sheared brushes remain on the existing trace path. */
static int V141MoverClass(AMover* M,const HBV3_State& S,const float* H)
{
 if(!M||!M->Brush||M->Brush->Nodes.Num()==0)return -2;
 float p[3],q[4];HBCCD_Hull box;V13Pose(S,p,q);
 if(!hbccd_hull(&box,q,q,H))return -2;
 FCoords L=M->ToLocal();
 FVector P=FVector(p[0],p[1],p[2]).TransformPointBy(L);
 p[0]=P.X;p[1]=P.Y;p[2]=P.Z;
 FVector axes[3];
 for(int i=0;i<3;i++){
  axes[i]=FVector(box.axis[i][0],box.axis[i][1],box.axis[i][2]).TransformVectorBy(L);
  if(Abs((axes[i]|axes[i])-1.f)>0.001f)return -2;
  for(int j=0;j<i;j++)if(Abs(axes[i]|axes[j])>0.001f)return -2;
  box.axis[i][0]=axes[i].X;box.axis[i][1]=axes[i].Y;box.axis[i][2]=axes[i].Z;
 }
 return hbconvex_pose(V13ReadNode,M->Brush,M->Brush->Nodes.Num(),M->Brush->RootOutside,p,&box,0.05f,NULL);
}
static bool V141Contact(AMover* M,const FVector& A,const FVector& B,FVector& P,FVector& N,float& T)
{
 if(!M||!M->Brush)return false;
 FCoords L=M->ToLocal();
 FVector LA=A.TransformPointBy(L),LB=B.TransformPointBy(L);
 if(V133Point(M->Brush,LA)!=-1.f||V133Point(M->Brush,LB)!=0.f)return false;
 const float a[3]={LA.X,LA.Y,LA.Z},b[3]={LB.X,LB.Y,LB.Z};
 T=V13Query(M->Brush,a,b,NULL);if(T<0||T>1)return false;
 FCheckResult Hit(1.f);
 if(M->Brush->LineCheck(Hit,M,B,A,FVector(0,0,0),0))return false;
 N=Hit.Normal;float len=appSqrt(N|N);
 if(len<0.9f||len>1.1f)return false;
 N=N/len;P=A+(B-A)*T;
 if(((B-A)|N)>=-0.001f)return false;
 return V133Point(M->Brush,(P+N*0.5f).TransformPointBy(L))==-1.f
  &&V133Point(M->Brush,(P-N*0.5f).TransformPointBy(L))==0.f;
}
void AHBVehicleBridge3D::execV141MoverProbe(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV141MoverProbe);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_OBJECT(AMover,M);P_GET_VECTOR(A);P_GET_VECTOR(B);P_GET_VECTOR(H);P_FINISH;
 HBV3_State S;HBV3_Reset(&S);S.pos_x_m=A.X/52.5f;S.pos_y_m=A.Y/52.5f;S.pos_z_m=A.Z/52.5f;
 const float h[3]={H.X,H.Y,H.Z};
 int first=V141MoverClass(M,S,h);
 S.pos_x_m=B.X/52.5f;S.pos_y_m=B.Y/52.5f;S.pos_z_m=B.Z/52.5f;
 int last=V141MoverClass(M,S,h);FVector P,N;float t=-1;
 if(!V141Contact(M,A,B,P,N,t))t=-1;
 *(FVector*)Result=FVector((FLOAT)first,(FLOAT)last,t);
 unguardexec;
}
/* Experimental stationary-mover endpoint guard. No moving brush CCD yet.
 * Do not block based on a bounding box or a nonblocking mover. */
static FVector V141GuardOne(AMover* M,FHBV3Runtime* R,bool Apply)
{
 if(!M||!M->Brush||!M->bCollideActors||!M->bBlockActors||M->bDeleteMe)return FVector(0,0,0);
 if(M->bInterpolating||(M->Velocity|M->Velocity)>0.01f)return FVector(0,0,0);
 const HBV3_State A=R->V13PreviousState,B=R->State;
 const float H[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
 int first=V141MoverClass(M,A,H),last=V141MoverClass(M,B,H);
 if(first<0||last<0)return FVector(-2,0,0);
 if(first==2||last!=2)return FVector(0,0,0);
 float best=2,t,T[14];FVector Points[14],Normals[14],P,N;int count=0;
 for(int i=0;i<14;i++){
  if(V141Contact(M,V134SamplePoint(A,H,i),V134SamplePoint(B,H,i),P,N,t)){
   Points[count]=P;Normals[count]=N;T[count]=t;count++;
   if(t<best)best=t;
  }
 }
 if(!count)return FVector(-1,0,0);
 if(!Apply)return FVector(1,best,0);
 float lo=0,hi=1;HBV3_State safe=A,mid=B;
 for(int i=0;i<12;i++){
  float f=(lo+hi)*0.5f;
  if(!hbvc_pose(&A,&B,f,&mid))return FVector(-2,0,0);
  int c=V141MoverClass(M,mid,H);
  if(c<0)return FVector(-2,0,0);
  if(c==2)hi=f;else lo=f;
 }
 if(!hbvc_pose(&A,&B,lo,&safe))return FVector(-2,0,0);
 float lambda[14]={0};int impulses=0;
 for(int pass=0;pass<24;pass++)for(int i=0;i<count;i++){
  if(T[i]>best+0.12f)continue;
  const float p[3]={Points[i].X/52.5f,Points[i].Y/52.5f,Points[i].Z/52.5f},n[3]={Normals[i].X,Normals[i].Y,Normals[i].Z};
  int applied=hbvc_project(&R->Config,&safe,p,n,&lambda[i]);
  if(applied<0)return FVector(-2,0,0);impulses+=applied;
 }
 int valid=V141MoverClass(M,safe,H);
 if(!impulses||(valid!=0&&valid!=1))return FVector(-1,0,0);
 float incoming=0;
 for(int i=0;i<count;i++){
  if(T[i]>best+0.12f)continue;
  const FVector r=Points[i]/52.5f-FVector(safe.pos_x_m,safe.pos_y_m,safe.pos_z_m);
  const FVector v=FVector(safe.vel_x_mps,safe.vel_y_mps,safe.vel_z_mps)+(FVector(safe.ang_x_radps,safe.ang_y_radps,safe.ang_z_radps)^r);
  incoming=Max(incoming,-(v|Normals[i]));
 }
 if(incoming>0.15f)return FVector(-1,0,0);
 R->State=safe;
 appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
 R->Telemetry.speed_mps=appSqrt(safe.vel_x_mps*safe.vel_x_mps+safe.vel_y_mps*safe.vel_y_mps+safe.vel_z_mps*safe.vel_z_mps);
 R->Telemetry.angular_speed_radps=appSqrt(safe.ang_x_radps*safe.ang_x_radps+safe.ang_y_radps*safe.ang_y_radps+safe.ang_z_radps*safe.ang_z_radps);
 return FVector(2,lo,incoming);
}
void AHBVehicleBridge3D::execV141MoverBounds(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV141MoverBounds);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_OBJECT(AMover,M);P_GET_UBOOL(MaxSide);P_FINISH;
 FVector Out(0,0,0);
 if(M&&M->Brush){FBox box=M->Brush->GetCollisionBoundingBox(M);if(box.IsValid)Out=MaxSide?box.Max:box.Min;}
 *(FVector*)Result=Out;
 unguardexec;
}
/* Diagnostic/render socket: measure actual mesh vertices, not actor cylinders.
 * For static meshes select material texture index and lateral half.
 * For a muzzle select the forwardmost vertex band. Returns local coordinates. */
void AHBVehicleBridge3D::execV142MeshSocket(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV142MeshSocket);
 P_GET_OBJECT(AActor,Part);P_GET_INT(TextureIndex);P_GET_INT(Side);P_GET_UBOOL(Tip);P_FINISH;
 FVector Out(0,0,0);
 if(Part&&Part->Mesh&&Part->Mesh->FrameVerts>0&&Part->Mesh->FrameVerts<100000){
  UMesh* M=Part->Mesh;
  TArray<FVector> V;V.Add(M->FrameVerts);
  M->GetFrame(&V(0),sizeof(FVector),GMath.UnitCoords,Part);
  FCoords L=Part->ToLocal();FBox total(0),chosen(0);
  for(int i=0;i<V.Num();i++){V(i)=V(i).TransformPointBy(L);total+=V(i);}
  if(TextureIndex>=0&&M->IsA(UStaticMesh::StaticClass())){
   UStaticMesh* S=(UStaticMesh*)M;S->SMTris.Load();
   for(int i=0;i<S->SMTris.Num();i++){
    const FStaticMeshTri& tri=S->SMTris(i);
    if(tri.GroupIndex>=S->SMGroups.Num()||S->SMGroups(tri.GroupIndex).Texture!=TextureIndex)continue;
    for(int k=0;k<3;k++){
     int idx=tri.iVertex[k];if(idx>=V.Num())continue;
     const FVector& p=V(idx);
     if((Side<0&&p.Y>=0)||(Side>0&&p.Y<=0))continue;
     chosen+=p;
    }
   }
  }else if(TextureIndex<0){
   for(int i=0;i<V.Num();i++){
    const FVector& p=V(i);
    if((Side<0&&p.Y>=0)||(Side>0&&p.Y<=0))continue;
    if(Tip&&p.X<total.Max.X-3.f)continue;
    chosen+=p;
   }
  }
  if(chosen.IsValid){
   Out=(chosen.Min+chosen.Max)*0.5f;
   if(Tip)Out.X=chosen.Max.X;
  }
 }
 *(FVector*)Result=Out;
 unguardexec;
}
void AHBVehicleBridge3D::execV141MoverGuard(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV141MoverGuard);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_UBOOL(Apply);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);ULevel* L=GetLevel();
 FVector Out(0,0,0);int checks=0,unknown=0;
 if(R&&R->V13HasPrevious&&L){
  float a[3],b[3],q[4];V13Pose(R->V13PreviousState,a,q);V13Pose(R->State,b,q);
  float radius=52.5f*appSqrt(R->Config.half_x_m*R->Config.half_x_m+R->Config.half_y_m*R->Config.half_y_m+R->Config.half_z_m*R->Config.half_z_m);
  for(int i=0;i<L->Actors.Num();i++){
   AActor* actor=L->Actors(i);
   if(!actor||!actor->IsA(AMover::StaticClass())||actor->bDeleteMe)continue;
   AMover* M=(AMover*)actor;
   if(!M->Brush||!M->bCollideActors||!M->bBlockActors)continue;
   FBox box=M->Brush->GetCollisionBoundingBox(M);
   if(!box.IsValid)continue;
   if(Max(a[0],b[0])+radius<box.Min.X||Min(a[0],b[0])-radius>box.Max.X||
      Max(a[1],b[1])+radius<box.Min.Y||Min(a[1],b[1])-radius>box.Max.Y||
      Max(a[2],b[2])+radius<box.Min.Z||Min(a[2],b[2])-radius>box.Max.Z)continue;
   checks++;FVector Q=V141GuardOne(M,R,Apply!=0);
   if(Q.X<0)unknown++;
   if(Q.X>0){Out=Q;if(Q.X==2)SyncOutputs3D(this);break;}
  }
 }
 *(FVector*)Result=FVector(Out.X,(FLOAT)checks,Out.X==2?Out.Z:(FLOAT)unknown);
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV135Wheel(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV135Wheel);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(Local);P_GET_FLOAT(Radius);P_GET_FLOAT(Width);P_GET_FLOAT(Steer);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);FVector Out(-2,-2,-2);
 if(R&&M&&Radius>0.1f&&Width>0.1f){
  float p[3],q[4],h[3]={Radius,Width,Radius};HBCCD_Hull box;
  V13Pose(R->State,p,q);
  if(hbccd_hull(&box,q,q,h)){
   for(int j=0;j<3;j++)p[j]+=Local.X*box.axis[0][j]+Local.Y*box.axis[1][j]+Local.Z*box.axis[2][j];
   float c=appCos(Steer),s=appSin(Steer);
   for(int j=0;j<3;j++){float x=box.axis[0][j],y=box.axis[1][j];box.axis[0][j]=c*x+s*y;box.axis[1][j]=c*y-s*x;}
   // Circumscribed and inscribed 12-sided prisms of a finite cylinder.
   int outer=hbconvex_tire(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,p,&box,0.05f,0,NULL);

   int inner=outer==0?0:hbconvex_tire(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,p,&box,0.05f,1,NULL);
   int result=outer<0||inner<0?-2:(outer==0?0:(inner==2?2:1));
   Out=FVector((FLOAT)result,(FLOAT)outer,(FLOAT)inner);
  }
 }
 *(FVector*)Result=Out;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV135Sweep(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV135Sweep);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_VECTOR(A);P_GET_VECTOR(B);P_GET_FLOAT(Radius);P_GET_FLOAT(Width);
 P_GET_FLOAT(SteerA);P_GET_FLOAT(SteerB);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);FVector Out(-2,0,1);
 if(R&&R->V13HasPrevious&&M){
  const float a[3]={A.X,A.Y,A.Z},b[3]={B.X,B.Y,B.Z};int calls=0,uncertain=0;
  float t=hbwheel_sweep(V13ReadNode,M,M->Nodes.Num(),M->RootOutside,&R->V13PreviousState,&R->State,a,b,Radius,Width,SteerA,SteerB,24,&calls,&uncertain);
  Out=FVector(t,(FLOAT)calls,(FLOAT)uncertain);
 }
 *(FVector*)Result=Out;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV136Forget(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV136Forget);
 P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);
 if(R){appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));R->V136HasSafe=0;R->V136SolidSteps=R->V136AirSteps=0;R->V154WheelCount=0;}
 unguardexec;
}
void AHBVehicleBridge3D::execNativeV136Recovery(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execNativeV136Recovery);
 FV15Scope V15(GetRuntime3D(this),0);
 P_GET_UBOOL(Grounded);P_GET_UBOOL(Airborne);P_GET_UBOOL(Apply);P_FINISH;
 UBOOL Ok=0;FHBV3Runtime* R=GetRuntime3D(this);UModel* M=V13Model(this);
 if(R&&M&&R->V13HasPrevious){
  const float h[3]={R->Config.half_x_m*52.5f,R->Config.half_y_m*52.5f,R->Config.half_z_m*52.5f};
  float p[3],q[4];V13Pose(R->State,p,q);
  float center=V13Query(M,p,p,NULL);
  R->V136SolidSteps=center==0.f?Min(10000,R->V136SolidSteps+1):0;
  R->V136AirSteps=Airborne?Min(10000,R->V136AirSteps+1):0;
  if(Grounded&&center==-1.f&&V134Class(M,R->State,h)==0){
   R->V136Safe=R->State;R->V136HasSafe=1;
  }
  if(Apply&&R->V136HasSafe&&(R->V136SolidSteps>=30||
    (R->V136AirSteps>=180&&R->State.pos_z_m<R->V136Safe.pos_z_m-95.f&&R->State.vel_z_mps<-5.f))){
   HBV3_State S=R->V136Safe;
   S.vel_x_mps=S.vel_y_mps=S.vel_z_mps=0;
   S.ang_x_radps=S.ang_y_radps=S.ang_z_radps=0;
   if(V134Class(M,S,h)==0&&HBV3_SetStateValidated(&R->State,&S)){
    R->V136SolidSteps=R->V136AirSteps=0;R->V136HasSafe=0;R->V154WheelCount=0;appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
    R->SuspensionPrepared=0;R->ContactCount=0;R->ContactOverflow=0;
    appMemzero(R->SuspensionHits,sizeof(R->SuspensionHits));
    appMemzero(R->SuspensionOutputs,sizeof(R->SuspensionOutputs));
    appMemzero(&R->Telemetry,sizeof(R->Telemetry));
    SyncOutputs3D(this);Ok=1;
   }
  }
 }
 *(UBOOL*)Result=Ok;
 unguardexec;
}
// Verified contact tag is transient and stripped before solver sorting.
static HBV3_Config V12StepConfig(FHBV3Runtime* R)
{
 HBV3_Config cfg=R->Config;
 float depth=0; int best=-1, coherent=1, i;
 for(i=0;i<R->ContactCount;i++){
  HBV3_Contact& c=R->Contacts[i];
  if(c.feature_id & 0x40000000u){
   c.feature_id &= ~0x40000000u;
   if(c.penetration_m>depth){depth=c.penetration_m;best=i;}
  }
 }
 if(best<0)return cfg;
 const HBV3_Contact& b=R->Contacts[best];
 for(i=0;i<R->ContactCount;i++){
  const HBV3_Contact& c=R->Contacts[i];
  if(c.nx*b.nx+c.ny*b.ny+c.nz*b.nz<0.25f)coherent=0;
 }
 const HBV3_State& s=R->State;
 float speed=sqrtf(s.vel_x_mps*s.vel_x_mps+s.vel_y_mps*s.vel_y_mps+s.vel_z_mps*s.vel_z_mps);
 cfg.max_position_correction_m=hbv12_recovery_limit(cfg.max_position_correction_m,depth,speed,coherent);
 return cfg;
}
void AHBVehicleBridge3D::execV141ManifoldStats(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV141ManifoldStats);
 P_FINISH;FHBV3Runtime* R=GetRuntime3D(this);
 *(FVector*)Result=R?FVector((FLOAT)R->V141Manifold.count,(FLOAT)R->V141Manifold.matches,(FLOAT)R->V141Manifold.reused):FVector(0,0,0);
 unguardexec;
}
void AHBVehicleBridge3D::execV141StepSuspended(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV141StepSuspended);
 FV15Scope V15(GetRuntime3D(this),1);
 P_GET_FLOAT(DT);P_GET_UBOOL(Warm);P_FINISH;
 FHBV3Runtime* R=GetRuntime3D(this);UBOOL Ok=0;
 if(R&&bReady&&R->SuspensionPrepared&&!R->ContactOverflow){
  HBV3_Config C=V12StepConfig(R);
  R->V13PreviousState=R->State;R->V13HasPrevious=0;
  if(!Warm)appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
  const HBV3_SuspensionTotals& S=R->PreparedSuspension;
  R->V159Legacy.count=0;Ok=hb3_step_external_cached_trace(Warm?&R->V141Manifold:NULL,&C,&R->State,R->Contacts,R->ContactCount,DT,&R->Telemetry,
   hb3_v(S.force_x_n,S.force_y_n,S.force_z_n),hb3_v(S.torque_x_nm,S.torque_y_nm,S.torque_z_nm),R->V158Record?&R->V159Legacy:NULL);
  if(Ok){R->V13HasPrevious=1;SyncOutputs3D(this);}else appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
  R->SuspensionPrepared=0;R->ContactCount=0;R->ContactOverflow=0;
  appMemzero(R->SuspensionHits,sizeof(R->SuspensionHits));
 }
 *(UBOOL*)Result=Ok;
 unguardexec;
}
/* V17.4 active verified CCD. The compound shape is still a provisional
 * authored approximation. Unknown or initial-overlap results are not
 * invented contact normals and remain explicit diagnostic failures. */
struct FV174Sweep { UModel* Model;HBM_Part Parts[8];INT Count;const float (*Samples)[3];INT SampleCount; };
static void V174Parts(FV174Sweep& Q,UModel* Model,const HBV3_Config& Config,AActor* Owner){
 Q.Model=Model;Q.Count=3;Q.Samples=NULL;Q.SampleCount=0;
 const float hx=Config.half_x_m*52.5f,hy=Config.half_y_m*52.5f,hz=Config.half_z_m*52.5f;
 HBM_Part Parts[3]={{{0,0,0},{.60f*hx,hy,hz}},{{.80f*hx,0,0},{.20f*hx,.80f*hy,.80f*hz}},{{-.80f*hx,0,0},{.20f*hx,.80f*hy,.80f*hz}}};
 appMemcpy(Q.Parts,Parts,sizeof(Parts));
}
static int V174Sweep(void* Context,const HBU_State* A,const HBU_State* B,HBU_Contact* Contact,double* Fraction){
 FV174Sweep& Q=*(FV174Sweep*)Context;
 if(!Q.Model)return -1;
 HBV3_State SA,SB;if(!hbu_export(A,&SA)||!hbu_export(B,&SB))return -1;
 float a[3],b[3],q0[4],q1[4];V13Pose(SA,a,q0);V13Pose(SB,b,q1);
 HBM_Result Ccd;
 int status=hbmotion_compound_query(V13ReadNode,Q.Model,Q.Model->Nodes.Num(),Q.Model->RootOutside,a,b,q0,q1,Q.Parts,Q.Count,.05f,.004f,160,&Ccd);
 if(status==0)return 0;
 if((status!=1||Ccd.hitFraction<=0||Ccd.hitPart<0)&&!Q.Samples)return -1;
 HBM_Query Arc;appMemzero(&Arc,sizeof(Arc));double dot=0;
 if(!hbm_quat(q0,Arc.q0)||!hbm_quat(q1,Arc.q1))return -1;
 for(int k=0;k<4;k++)dot+=Arc.q0[k]*Arc.q1[k];
 if(dot<0){for(int k=0;k<4;k++)Arc.q1[k]=-Arc.q1[k];dot=-dot;}
 Arc.angle=acos(Min(1.,dot));
 for(int k=0;k<3;k++){Arc.a[k]=a[k];Arc.b[k]=b[k];}
 /* Verify a free-to-solid point chord against actual BSP, never use an
  * inflated broadphase normal. Search corners and face centers. */
 float best=2.f;FVector BestP(0,0,0),BestN(0,0,0);double BestLocal[3]={0,0,0};
 for(int sample=0;sample<3;sample++){
  float t=(status==1&&Ccd.hitFraction>0)?(sample==0?Ccd.hitFraction:sample==1?Min(1.f,Ccd.hitFraction+.02f):1.f):(sample==0?.5f:sample==1?.75f:1.f);
  float mid[3],q[4];hbm_at(&Arc,t,mid,q);
  double qStart[4],qMid[4];if(!hbm_quat(q0,qStart)||!hbm_quat(q,qMid))return -1;
  for(int part=0;part<(Q.Samples?1:Q.Count);part++)for(int i=0;i<(Q.Samples?Q.SampleCount:14);i++){
   double L[3],ra[3],rb[3];for(int j=0;j<3;j++){
    float sign=0;if(i<8)sign=(i&(1<<j))?1.f:-1.f;
    else if((i-8)/2==j)sign=((i-8)&1)?1.f:-1.f;
    L[j]=Q.Samples?Q.Samples[i][j]:Q.Parts[part].offset[j]+sign*Q.Parts[part].half[j];
   }
   hu_rot(qStart,L,ra);hu_rot(qMid,L,rb);
   FVector X(a[0]+ra[0],a[1]+ra[1],a[2]+ra[2]),Y(mid[0]+rb[0],mid[1]+rb[1],mid[2]+rb[2]),P,N;float hit;
   if(V133Contact(Q.Model,X,Y,P,N,hit)&&hit*t<best){
    best=hit*t;BestP=P;BestN=N;for(int j=0;j<3;j++)BestLocal[j]=L[j]/52.5;
   }
  }
  if(best<=1)break;
 }
 if(best>1)return -1;
 appMemzero(Contact,sizeof(*Contact));Contact->wheel=-1;Contact->mu=.4;
 Contact->point[0]=BestP.X/52.5;Contact->point[1]=BestP.Y/52.5;Contact->point[2]=BestP.Z/52.5;
 Contact->normal[0]=BestN.X;Contact->normal[1]=BestN.Y;Contact->normal[2]=BestN.Z;
 for(int j=0;j<3;j++)Contact->local[j]=BestLocal[j];
 *Fraction=Max(0.,Min((double)Ccd.safeFraction,(double)best));
 return 1;
}
/* Experimental exclusive dynamics path. Legacy world-query samples remain
 * inputs; legacy spring/tire/hard-stop response is not applied on this path. */
void AHBVehicleBridge3D::execV171Step(FFrame& Stack,RESULT_DECL)
{
 guard(AHBVehicleBridge3D::execV171Step);
 P_GET_FLOAT(DT);P_GET_INT(Count);P_GET_ARRAY_REF(TArray<FVector>,Specs);
 P_GET_ARRAY_REF(TArray<FVector>,Controls);P_GET_ARRAY_REF(TArray<FVector>,History);
 P_GET_ARRAY_REF(TArray<FVector>,Results);P_GET_VECTOR(ProposedUU);P_GET_UBOOL(AuditCCD);P_FINISH;
 *(UBOOL*)Result=0;
 FHBV3Runtime* R=GetRuntime3D(this);
 if(!R||!bReady||Count<1||Count>HBU_WHEELS||(Specs->Num()!=Count&&Specs->Num()!=Count+3)||Controls->Num()!=Count||History->Num()!=Count||DT<=0||DT>.05f)return;
 Results->SetSize(Count+3);
 for(int i=0;i<Results->Num();i++)(*Results)(i)=FVector(0,0,0);
 (*Results)(Count)=FVector(-1,0,0);
 if(R->ContactOverflow)return;
 HBU_Model M;HBU_State S;HBU_Report Report;HBV3_State Body;
 HBU_Contact C[HBU_CONTACTS];HBU_Control Ctrl[HBU_WHEELS];
 int wheelRows[HBU_WHEELS],nc=0;double radii[HBU_WHEELS],inertia[HBU_WHEELS],mass[HBU_WHEELS],lengths[HBU_WHEELS];
 const double F[3]={0,0,0},T[3]={0,0,0};
 HBV3_SuspensionConfig cfg[HBU_WHEELS];
 appMemzero(C,sizeof(C));appMemzero(Ctrl,sizeof(Ctrl));
 for(int i=0;i<Count;i++){
  if(!R->SuspensionConfigured[i])return;
  cfg[i]=R->SuspensionConfigs[i];
  cfg[i].min_length_m=Max(cfg[i].min_length_m,Min((*History)(i).Z,cfg[i].rest_length_m));
  mass[i]=.12*R->Config.mass_kg/Count;radii[i]=(*Specs)(i).X;inertia[i]=(*Specs)(i).Y;
  lengths[i]=R->SuspensionHits[i].has_contact?R->SuspensionHits[i].length_m:cfg[i].rest_length_m;
  lengths[i]=hu_clip(lengths[i],cfg[i].min_length_m,cfg[i].max_length_m);
  Ctrl[i].steer=(*Controls)(i).X;Ctrl[i].driveTorque=(*Controls)(i).Y;Ctrl[i].brakeTorque=(*Controls)(i).Z;
  wheelRows[i]=-1;
 }
 if(!R->V171Ready||R->V171Model.count!=Count){
  (*Results)(Count).X=-2;
  if(!hbu_configure_drive(&M,&R->Config,cfg,mass,radii,inertia,Count)||!hbu_init(&S,&M,&R->State,lengths))return;
  for(int i=0;i<Count;i++){S.spin[i]=(*History)(i).X;S.spinAngle[i]=(*History)(i).Y;S.steer[i]=Ctrl[i].steer;}
  }else{M=R->V171Model;S=R->V171State;}
 if(Specs->Num()==Count+3){
  FVector A=(*Specs)(Count),B=(*Specs)(Count+1),C0=(*Specs)(Count+2);
  M.antiRoll[0]=Clamp(A.X,0.f,50000.f);M.antiRoll[1]=Clamp(A.Y,0.f,50000.f);M.antiRoll[2]=.7*M.antiRoll[1];
  M.antiRollDamping=Clamp(A.Z,0.f,5000.f);M.antiRollMax=Clamp(B.X,0.f,20000.f);
  M.tireLongCoeff=Clamp(B.Y,0.f,20.f);M.tireLateralCoeff=Clamp(B.Z,0.f,20.f);
  M.aero=Clamp(C0.X,0.f,100.f);M.bumpZone=Clamp(C0.Y,0.f,.05f);M.roadSpeed=Clamp(C0.Z,0.f,20.f);
 }
 for(int i=0;i<Count;i++){
  const HBV3_SuspensionHit& H=R->SuspensionHits[i];
  if(!H.has_contact||H.length_m>cfg[i].max_length_m+.01f)continue;
  double a[3];hu_rot(S.rot,M.wheel[i].axis,a);
  if(-(a[0]*H.nx+a[1]*H.ny+a[2]*H.nz)<cfg[i].min_normal_alignment)continue;
  HBU_Contact& X=C[nc];wheelRows[i]=nc++;X.wheel=i;X.mu=(*Specs)(i).Z;
  X.point[0]=H.point_x_m;X.point[1]=H.point_y_m;X.point[2]=H.point_z_m;
  X.normal[0]=H.nx;X.normal[1]=H.ny;X.normal[2]=H.nz;
  X.surface[0]=H.surface_vel_x_mps;X.surface[1]=H.surface_vel_y_mps;X.surface[2]=H.surface_vel_z_mps;
 }
 const double inverse[4]={S.rot[0],-S.rot[1],-S.rot[2],-S.rot[3]};
 for(int i=0;i<R->ContactCount;i++){
  const HBV3_Contact& H=R->Contacts[i];
  if(nc>=HBU_CONTACTS)return;
  HBU_Contact& X=C[nc++];X.wheel=-1;X.mu=H.friction;
  X.point[0]=H.point_x_m;X.point[1]=H.point_y_m;X.point[2]=H.point_z_m;
  X.normal[0]=H.nx;X.normal[1]=H.ny;X.normal[2]=H.nz;
  X.surface[0]=H.surface_vel_x_mps;X.surface[1]=H.surface_vel_y_mps;X.surface[2]=H.surface_vel_z_mps;
  /* Legacy hull plane is sampled at proposed translation/current rotation. */
  double v[3]={H.point_x_m-H.nx*H.penetration_m-ProposedUU.X/52.5,
   H.point_y_m-H.ny*H.penetration_m-ProposedUU.Y/52.5,H.point_z_m-H.nz*H.penetration_m-ProposedUU.Z/52.5};
  hu_rot(inverse,v,X.local);
 }
  /* Add actual finite wheel-volume contacts as independent wheel rows.
  * Retain one owner for normal support; only uncovered normals get
  * extra rows. Reuse the verified BSP/terrain/mesh narrowphase. */
 INT volumeRows=0,volumeUnknown=0;
 AActor* Context=Owner?Owner:this;ULevel* Level=Context->GetLevel();
 if(Level){
  HBV3_State Current;
  if(!hbu_export(&S,&Current))return;
  UBOOL old159=R->V159Enabled,old160=R->V160Enabled;R->V159Enabled=R->V160Enabled=1;
  for(INT i=0;i<Count;i++){
   FV153Query Q;HBA_Wheel W;appMemzero(&W,sizeof(W));Q.Runtime=R;
   if(wheelRows[i]>=0){const HBU_Contact& X=C[wheelRows[i]];Q.V159Support=FVector(X.normal[0],X.normal[1],X.normal[2]).SafeNormalSlow();}
   const float radius=(*Specs)(i).X*52.5f;
   const float width=Owner&&!appStricmp(Owner->GetClass()->GetName(),TEXT("HB2Bulldog"))?47.6568f:.4f*radius;
   if(!V154QueryAt(Q,Level,Context,Current,cfg[i],(float)S.q[i],FVector(radius,width,(float)S.steer[i]),W)){volumeUnknown++;continue;}
   volumeUnknown+=Q.Unknown+Q.Backfaces;
   for(INT j=0;j<Q.ManifoldCount&&nc<HBU_CONTACTS-2;j++){
    const HBVolContact& V=Q.Manifold[j];const HBV3_Contact& H=V.solver;
    if(H.penetration_m<.006f||V.sphere<0||V.sphere>=9)continue;
    FVector N(H.nx,H.ny,H.nz);if(wheelRows[i]>=0&&(N|Q.V159Support)>.8f)continue;
    bool Duplicate=false;for(INT k=0;k<nc;k++)if(C[k].wheel==i&&(N|FVector(C[k].normal[0],C[k].normal[1],C[k].normal[2]))>.96f){Duplicate=true;break;}
    if(Duplicate)continue;
    HBU_Contact& X=C[nc++];X.wheel=i;X.mu=(*Specs)(i).Z;X.proxyRadius=Q.Radius;
    X.point[0]=H.point_x_m;X.point[1]=H.point_y_m;X.point[2]=H.point_z_m;
    X.normal[0]=H.nx;X.normal[1]=H.ny;X.normal[2]=H.nz;
    X.surface[0]=H.surface_vel_x_mps;X.surface[1]=H.surface_vel_y_mps;X.surface[2]=H.surface_vel_z_mps;
    double d[3],local[3];for(INT k=0;k<3;k++)d[k]=Q.Centers[V.sphere][k]-(k==0?Q.Center.X:k==1?Q.Center.Y:Q.Center.Z)/52.5;
    hu_rot(inverse,d,local);double cs=cos(S.steer[i]),sn=sin(S.steer[i]);
    X.local[0]=cs*local[0]+sn*local[1];X.local[1]=-sn*local[0]+cs*local[1];X.local[2]=local[2];
    volumeRows++;
   }
  }
  R->V159Enabled=old159;R->V160Enabled=old160;
 }
 (*Results)(Count).X=-3;
 appMemzero(&Report,sizeof(Report));FV174Sweep Sweep;V174Parts(Sweep,AuditCCD?V13Model(this):NULL,R->Config,Owner);if(!hbu_step_drive_swept(&M,&S,C,nc,Ctrl,F,T,DT,&Report,Sweep.Model?V174Sweep:NULL,&Sweep)){debugf(TEXT("V173_REJECT reason=%d wheel=%d value=%f passes=%d rows=%d"),Report.failure,Report.failedWheel,Report.failureValue,Report.passes,nc);return;}if(!hbu_export(&S,&Body)){debugf(TEXT("V173_REJECT export"));return;}
 if(Report.frictionFallbacks||Report.retries)debugf(TEXT("V173_RECOVER friction=%d retries=%d substeps=%d residual=%f"),Report.frictionFallbacks,Report.retries,Report.substeps,Report.residual);if(volumeRows)debugf(TEXT("V175_VOLUME rows=%d unknown=%d"),volumeRows,volumeUnknown);if(Report.ccdApplied)debugf(TEXT("V174_CCD applied=%d unknown=%d checks=%d"),Report.ccdApplied,Report.ccdUnknown,Report.ccdChecks);(*Results)(Count+1)=FVector(-3,0,0);
 if(AuditCCD){
  UModel* Model=V13Model(this);
  if(Model){
   float A[3],B[3],Q0[4],Q1[4];V13Pose(R->State,A,Q0);V13Pose(Body,B,Q1);
   const float hx=R->Config.half_x_m*52.5f,hy=R->Config.half_y_m*52.5f,hz=R->Config.half_z_m*52.5f;
   /* Diagnostic-only authored approximation, not measured mesh hull. */
   HBM_Part Parts[3]={{{0,0,0},{.60f*hx,hy,hz}},{{.80f*hx,0,0},{.20f*hx,.80f*hy,.80f*hz}},{{-.80f*hx,0,0},{.20f*hx,.80f*hy,.80f*hz}}};
   HBM_Result Ccd;int status=hbmotion_compound_query(V13ReadNode,Model,Model->Nodes.Num(),Model->RootOutside,A,B,Q0,Q1,Parts,3,.05f,.002f,128,&Ccd);
   (*Results)(Count+1)=FVector(status,Ccd.safeFraction,Ccd.hitFraction);
   (*Results)(Count+2)=FVector(Ccd.calls,Ccd.uncertain,Ccd.hitPart);
  }
 }
 R->V13PreviousState=R->State;R->V13HasPrevious=1;
 R->V171Model=M;R->V171State=S;R->V171Ready=1;R->State=Body;
 appMemzero(&R->Telemetry,sizeof(R->Telemetry));
 R->Telemetry.speed_mps=(float)sqrt(Body.vel_x_mps*Body.vel_x_mps+Body.vel_y_mps*Body.vel_y_mps+Body.vel_z_mps*Body.vel_z_mps);
 R->Telemetry.angular_speed_radps=(float)sqrt(Body.ang_x_radps*Body.ang_x_radps+Body.ang_y_radps*Body.ang_y_radps+Body.ang_z_radps*Body.ang_z_radps);
 R->Telemetry.contact_count=R->Telemetry.unique_contact_count=(float)nc;R->Telemetry.max_penetration_m=(float)Report.maxPen;R->Telemetry.solver_iterations=(float)Report.passes;
 appMemzero(R->SuspensionOutputs,sizeof(R->SuspensionOutputs));
 for(int i=0;i<Count;i++){
  HBV3_SuspensionOutput& O=R->SuspensionOutputs[i];const HBU_Wheel& W=M.wheel[i];
  O.length_m=(float)S.q[i];O.compression_m=(float)Max(0.,W.rest-S.q[i]);O.compression_rate_mps=(float)-S.qd[i];
  O.spring_force_n=(float)(W.spring*O.compression_m);O.damper_force_n=(float)(-(S.qd[i]<0?W.compression:W.rebound)*S.qd[i]);
    double axis[3];hu_rot(S.rot,W.axis,axis);double load=0;
  for(INT k=0;k<nc;k++)if(C[k].wheel==i){double align=-hu_dot(axis,C[k].normal,3);if(align>.35)load+=Report.normalImpulse[k]*align/DT;}
  O.normal_load_n=(float)load;O.status=load>1e-4?HBV3_SUSPENSION_ACTIVE:HBV3_SUSPENSION_OUT_OF_REACH;
  (*Results)(i)=FVector((float)(S.q[i]*52.5), (float)S.spin[i], (float)S.spinAngle[i]);
 }
 (*Results)(Count)=FVector((float)Report.residual,(float)Report.maxFrictionUtil,(float)Report.maxPen);
 R->ContactCount=0;R->ContactOverflow=0;R->SuspensionPrepared=0;appMemzero(R->SuspensionHits,sizeof(R->SuspensionHits));
 SyncOutputs3D(this);*(UBOOL*)Result=1;
 unguardexec;
}
void AHBVehicleBridge3D::execNativeStepSuspended(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeStepSuspended);
 FV15Scope V15(GetRuntime3D(this),1);
	P_GET_FLOAT(DeltaSeconds);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R && bReady)
	{
		UBOOL StepOk = 0;
        appMemzero(&R->V141Manifold,sizeof(R->V141Manifold));
  HBV3_Config StepCfg=V12StepConfig(R);
  R->V13PreviousState=R->State;R->V13HasPrevious=0;
		if (!R->ContactOverflow)
		{
			// Tyre and anti-roll impulses are applied between preparation and
			// integration. Both use the same pre-impulse suspension sample.
			if (R->SuspensionPrepared)
				StepOk = hb3_step_with_suspension(&StepCfg, &R->State,
					R->Contacts, R->ContactCount, DeltaSeconds, &R->Telemetry,
					&R->PreparedSuspension);
			else if (SuspensionConfigured(R))
				StepOk = HBV3_StepSuspended(&StepCfg, &R->State,
					R->Contacts, R->ContactCount, R->SuspensionConfigs,
					R->SuspensionHits, DeltaSeconds, &R->Telemetry,
					R->SuspensionOutputs);
		}
		R->SuspensionPrepared = 0;
		R->ContactCount = 0;
		R->ContactOverflow = 0;
		appMemzero(R->SuspensionHits, sizeof(R->SuspensionHits));
		if (StepOk)
		{
			R->V13HasPrevious=1;SyncOutputs3D(this);
			Ok = 1;
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}

void AHBVehicleBridge3D::execNativeStep(FFrame& Stack, RESULT_DECL)
{
	guard(AHBVehicleBridge3D::execNativeStep);
 FV15Scope V15(GetRuntime3D(this),1);
	P_GET_FLOAT(DeltaSeconds);
	P_FINISH;
	UBOOL Ok = 0;
	FHBV3Runtime* R = GetRuntime3D(this);
	if (R && bReady)
	{
		R->SuspensionPrepared = 0;
		UBOOL StepOk = !R->ContactOverflow &&
			HBV3_Step(&R->Config, &R->State,
				R->Contacts, R->ContactCount, DeltaSeconds, &R->Telemetry);
		R->ContactCount = 0;
		R->ContactOverflow = 0;
		if (StepOk)
		{
			SyncOutputs3D(this);
			Ok = 1;
		}
	}
	*(UBOOL*)Result = Ok;
	unguardexec;
}
