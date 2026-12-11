/*=============================================================================
	HB227NativeBridgePrivate.h
=============================================================================*/
#pragma once

#include "Engine.h"
#include "HBVehicleCore.h"
#include "HBVehicleCore3D.h"
#include "HBVehicleUnified.h"
#include "HB227NativeBridgeClasses.h"

struct FHBVRuntime
{
	HBV_Config Config;
	HBV_State State;
	HBV_Input Input;
	HBV_Telemetry Telemetry;
};

struct FV151TraceKey {
 DWORD Bits[11];
};
struct FV151TraceEntry {
 FV151TraceKey Key;
 DWORD Epoch;
 INT Phase;
 AActor* Hit;
 FVector Loc,Normal;
};
struct FV151TraceStats {
 INT Queries,Repeats,SamePhase,SameResult,Changed,WorldSame,MissSame,OtherSame,Overflow;
 INT ByKind[5],RepeatKind[5],PhaseSameKind[5];
};
struct FHBV3Runtime
{
	HBV3_Config Config;
	HBV3_State State;
 HBU_Model V171Model;HBU_State V171State;UBOOL V171Ready;
	HBV3_Contact Contacts[HBV3_MAX_CONTACTS];
	INT ContactCount;
	UBOOL ContactOverflow;
	HBV3_Telemetry Telemetry;
	HBV3_SuspensionConfig SuspensionConfigs[HBV3_SUSPENSION_POINTS];
	HBV3_SuspensionHit SuspensionHits[HBV3_SUSPENSION_POINTS];
	HBV3_SuspensionOutput SuspensionOutputs[HBV3_SUSPENSION_POINTS];
	UBOOL SuspensionConfigured[HBV3_SUSPENSION_POINTS];
	HBV3_SuspensionTotals PreparedSuspension;
	UBOOL SuspensionPrepared;
 FLOAT V14StaticLoad;
 HBV3_ManifoldCache V141Manifold;
 HBV3_State V13PreviousState;
 UBOOL V13HasPrevious;
 HBV3_State V136Safe;
 UBOOL V136HasSafe;
 INT V136SolidSteps,V136AirSteps;
 UBOOL V15Enabled;
 INT V15Calls[3];
 double V15Seconds[3];
 DWORD V151Epoch;
 FV151TraceEntry V151Entries[512];
 FV151TraceStats V151;
 INT V152Batches,V152Rays,V152Hits;
 FLOAT V154Q[6],V154Qd[6],V154Steer[6];INT V154WheelCCDChecks,V154WheelCCDHits,V154WheelCCDUnknown;
 INT V154WheelCount;INT V155StopSamples,V155StopRows;FLOAT V155BelowUU;void* V154Spatial;UBOOL V154SpatialDisabled;INT V154BVHBuilds,V154BVHQueries,V154BVHCandidates,V154BVHScanned;
 INT V154Calls,V154Rows,V154Impulses,V154Split,V154Rejected,V154HullFixed,V154CCD,V154Uncertain;
 UBOOL V159Enabled,V160Enabled;INT V160PGSCalls,V160PGSBad;FLOAT V160PGSPeak,V160SplitPeak;FVector V160PGSLast,V163Energy,V163Balance,V163Targets[36];INT V160PassLimit;INT V160Class[7],V160TerrainWeld,V160MeshWeld,V160FaceValid,V160FaceUnknown;INT V159Class[7],V159Welded,V159Removed;UBOOL V158Record;INT V158Count;FVector V158Data[96];HBV3_LegacyTrace V159Legacy;INT V159ImpulseCount;FVector V159ImpulseData[288];
};
