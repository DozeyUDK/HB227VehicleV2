//=============================================================================
// HB2Body ?????????????????? P0 native-solver test body. PHYS_None, no PhysX.
// Patterns from Raycast backup: visual mesh follower, floor Trace, chase cam later.
//=============================================================================
class HB2Body expands Actor;



var() int ArmorMaxHP;
var int ArmorHP;
var bool bArmorInitialized,bArmorDestroyed,bArmorSmokeDone;
var HB2ArmorTarget ArmorTargets[3],ArmorProbe;
var float ArmorHazardAccum,ArmorLastDamageTime,ArmorTestStart;
var int ArmorTestPhase,ArmorTestHP;
var Pawn ArmorLastInstigator;
var vector ArmorLastHit;
var name ArmorLastDamageType;
var int ArmorLastDamage;

// KWI1: measured rigid surface velocity, sampled once per engine frame.
struct KWITrack
{
 var Mover Surface;
 var vector Pos, PrevPos, X, Y, Z, PrevX, PrevY, PrevZ;
 var float Dt, Stamp;
};
var array<KWITrack> KWITracks;
var bool bKWI,bKWICandidate,bKWI3,bKWITime;
var float KWIPlaneAge;
var int KWI3PredictCount,KWI3GeomMoverCount,KWI3PredictTotal;
var float KWIFrameTime, KWINextLog;
var HBVehicleBridge3D Core;
var HB2Vis Vis;
var HB2Vis VisNose;
var HB2Vis VisTail;
var HB2Vis VisWheels[6];
var() int WheelCount;
var() bool bVisualWheelsEnabled;
var float WheelSpinRad[6];
// P2.7 independently integrated four wheel angular speeds (rad/s).
var float WheelOmegaRadps[6];
var float WheelDriveTorqueNm[6];
var int ForwardGear;
var float EngineRPM, LastDriveMaxWheelSlipMps;
var int DriveDirection;
var int LastEngagedDirection;
var float GearShiftCooldownSec; var float V180DirectionBrake,V181SoundRPM;
var float LastAntiRollFrontN, LastAntiRollRearN;
var int AntiRollImpulseFailureCount;
var string LastRecoverReason;
var float LastRecoverYawRad;
var bool bLastRecoverOK;
var() float MassKg;
var() float HalfExtentUU;      // longest half-extent (legacy isotropic traces)
var() vector ChassisHalfUU;    // true OBB half-size X/Y/Z in UU
var() string ChassisProfile;   // "legacy_cube" or "p15_vehicle"
var() float FaceNeighborSepUU; // P1.3c second-corner promotion, world UU
var() bool bDrawChassisDebug;
var() float Restitution;
var() float Friction;
var() bool bDiagnosticLog;
var() float DiagnosticInterval;

var float AccumDt;
var float FixedDt;
var int MaxSubsteps;
var float NextLogTime;
var bool bReady;
var vector LastSafeLoc;
var int ContactCount;
var float LastMaxPenUU;
var() bool bV111LocalBSPDepth,bV112BSPWheelObstacle,bV113WheelRecovery,bV114LandingDamping;
var() bool bV121FiniteManifold,bV122Recovery,bV123WheelGeometry;
var() bool bV125ActiveDrive,bV125TractionRecovery,bV125FrontGrip,bV125SteerEnvelope;
var() bool bV13Diagnostic,bV131ConvexAudit,bV132MotionAudit;
var() bool bV134Guard,bV135WheelAudit,bV136Recovery;
var() bool bV137VisualTravel,bV137Steer;
var() bool bV14Jounce,bV14Ackermann,bV14Relaxation;
var() bool bV141MoverGuard,bV141WarmStart;
var() bool bV143Steering,bV143Downhill;
var() bool bV144LowLock,bV144FrontGrip;
var float V143AppliedSteer,V143GradeAccel,V143RetarderTarget;
var float V185Support;
var int V141MoverChecks,V141MoverApplied,V141MoverUnknown,V141WarmMatches,V141WarmReused;
var float V141MoverSec,V141MoverPeakSec;
var float V14Slip[6];
var int V137OvertravelSamples;
var float V137PeakOvertravelUU,V137PeakBumpLoadN;
var int V134Candidates,V134Applied,V134Unresolved,V135Samples,V135Clear,V135Overlap,V135Ambiguous,V135Unknown,V136Recovered;
var int V135SweepClear,V135SweepOverlap,V135SweepUnknown,V135SweepUncertain,V135SweepCalls;
var float V135PreviousLength[6],V135PreviousSteer;
var int V132Samples,V132Clear,V132StartOverlap,V132MotionOverlap,V132Unknown,V132Uncertain,V132Calls;
var int V132FallbackChecks,V132FallbackVerified;
var int V131Samples,V131Clear,V131Boundary,V131Overlap,V131Unknown,V131Rejected,V131EndBound,V131NewOverlap;
var int V13Samples,V13Unknown,V13Bound,V13Corner,V13CenterEnter,V13CenterSolid;
var int V125DriveReleased,V125TractionRecovered,V125FrontPrioritized;
var int V121Checks,V121Rejects,V121Reduced,V121Ambiguous,V122DeepContacts;
var bool bV121LastVerified;
var int V112WallContacts,V113Recovered,V114LandingEvents;
var float V114LastReboundBefore,V114LastReboundAfter;
var int V111DepthChecks,V111DepthRejects,V111DepthReduced;
var float V111MaxDepthDelta;
var Actor LastHitActor;
var string LastHitKind; // BSP / StaticMesh / Actor / None
var int TotalStepCount;
var int StepFailureCount;
var int ActorSyncFailureCount;
var int NonFiniteStateCount;
var int ReliablePointContactCount;
var int ReliableSweepPointCount;
var int FallbackPointContactCount;
var int DuplicateContactCount;
var bool bLastStepOK;
var bool bLastActorSyncOK;
var bool bLoggedLineSemantics;
var bool bLoggedExtentSemantics;
var vector LastContactPointUU;
var vector LastSweepCenterUU;
var float LastSweepPointOffsetUU;
var string LastReliableSweepHitKind;

// These mirror the fixed Core3D configuration set during initialization and
// keep world-query prediction identical to the native semi-implicit step.
var vector CoreGravityMps2;
var float CoreLinearDamping;

// P1: four independent massless suspension support points. Geometry remains
// in Unreal units here and is converted exactly once at the native boundary.
var() bool bSuspensionEnabled;
var() vector SuspensionAttachmentUU[6];
var() vector SuspensionAxisBody[6];
var() float SuspensionRestUU[6];
var() float SuspensionMinUU[6];
var() float SuspensionMaxUU[6];
var() float WheelRadiusUU[6];
var() float SuspensionSpringNpm[6];
var() float SuspensionDamperCompressionNspm[6];
var() float SuspensionDamperReboundNspm[6];
var() float SuspensionBumpStopNpm[6];
var() float SuspensionMinNormalAlignment[6];
var int WheelContactCount;
var int SuspensionHitFailureCount;
var int SuspensionThreeContactStepCount;
var int SuspensionContactLossStepCount;
// Bounded transition telemetry: exact step when real ground support vanishes.
var int WheelContactTransitionLogCount;
var float NextWheelContactTransitionLogTime[6];
var vector LastWheelHitUU[6];
var vector LastWheelNormal[6];
var float LastWheelLengthUU[6];
var Actor LastWheelHitActor[6];
var float PrevWheelLengthUU[6];
var vector PrevWheelNormal[6];
var byte PrevWheelHadContact[6];
var float LastWheelLengthDeltaUU[6];
var float LastWheelCompressRateMps[6];
var float LastWheelSpringN[6];
var float LastWheelDamperN[6];
var string LastWheelContactSource[6];
var int WheelGeomGlitchCount;
var int WheelRealImpactCount;
var float MaxWheelLengthJumpUU;
var bool bLogWheelContact;
var int LastWheelProbePick[6];
var int LastWheelProbeCount[6];
var float LastWheelProbeMinL[6];
var float LastWheelProbeMaxL[6];
var float LastWheelBumpN[6];
var float LastWheelDlRateMps[6];
var bool bLogRide;
var bool bLogLandingTrace;
var bool bRefineWheelSupport;
var bool bProjectWheelTangent;
var bool bVerifyMeshFootprints;
var bool bResampleChassisSweep;
var bool bSampleMeshBelly;
var bool bMeshBellySkidFriction;
var bool bConfirmDeepWheelHits;
var string LastRideTag;
var float LastVertAccelMps2;
var float LastRollAccelRadps2;
var float LastChassisJnN;
var float LastKeJ;
var string LastRideCause;
var float MaxVertAccelMps2;
var float MaxRollAccelRadps2;
var int MaxVertAccelStep;
var int MaxRollAccelStep;
var string MaxVertAccelCause;
var string MaxRollAccelCause;
var int MaxVertAccelWheel;
var int MaxRollAccelWheel;
var int LastChassisSkipCount;

// P2.6b: one finite wheel-obstacle contact per wheel, separate from chassis
// contacts. Current implementation tests static meshes only; not a sphere sweep.
var() bool bWheelObstacleContactsEnabled;
var int WheelObstacleContactCount;
var int WheelObstacleContactTotal;
var int WheelObstacleProbeHitTotal;
var float NextWheelObstacleEventLogTime;
var float WheelObstacleLastPenUU;
var int WheelObstacleLastWheel;
var vector WheelObstacleLastNormal;
var vector WheelObstacleLastPointUU;
var Actor WheelObstacleLastActor;
var int ChassisAABBRejectCount;
var int ChassisFootprintRejectCount;
var int ChassisBellyPreservedCount;

// External test impulse (UU/s) applied once then cleared.
var vector PendingImpulseUU;

// Manual drive (not P0 auto).
var float LastGas, LastSteer, LastBrake;
var bool bDriverActive;
var() string SteerMode; // "yaw" (default) or "strafe_diag" (P0 lateral impulse)
var() float DriverMaxYawRateRadps;
var() float DriverYawRiseRateRadps2;
var() float DriverYawNeutralRateRadps2;
var() float DriverYawReverseRateRadps2;
var() float DriverMaxControlDt;
var float LastYawTargetRadps;
var float LastYawCorrectionRadps;
var float LastYawControlDt;
var float NextYawControlLogTime;

// P1.4 coast / resistance. Applied in the fixed physics step via
// NativeApplyImpulseAtPoint. Engine brake is a prototype load term, not a
// drivetrain. Wheel-dependent terms require a current suspension hit.
var() bool bCoastResistanceEnabled;
var() float RollingResistanceCoeff;
var() float AeroDragNsp2;
var() float EngineBrakeLoadCoeff;
var() float SpaceBrakeLoadCoeff;
var() float CoastSpeedDeadzoneMps;
var() float DriverAccelMps2;
// Manual Bulldog profile: high low-speed tractive demand, falling to zero
// near road speed. This is a wheel-force demand curve, not an RPM gearbox.
var() bool bDieselDriveCurve;
var() bool bLevelRestHoldEnabled;
var() float DieselLaunchAccelMps2;
var() float DieselMaxSpeedMps;
// Manual/Spire 4WD with wheel rotational inertia, gearbox and redline.
var() bool bTorque4WDEnabled;
var() float EnginePeakTorqueNm, EngineIdleRPM, EngineRedlineRPM;
var() float FinalDriveRatio, GearRatio1, GearRatio2, GearRatio3, GearRatio4, ReverseGearRatio;
var() float TransmissionEfficiency, WheelInertiaKgM2;
var() float MaxRoadSpeedMps;
var() bool bRetarderEnabled;
var() float RetarderGain, RetarderMaxDecelMps2, RetarderDeadbandMps;
var float LastRetarderAccel, LastRetarderImpulseNs, RetarderForwardSpeed;
var() bool bV10Profile,bV101BSPGuard;
var int V101GuardHits;
var float PerfSusp,PerfContacts,PerfTires,PerfNative,PerfSync,PerfTotal,PerfPeak,PerfNext;
var int PerfSteps,PerfFrames;
var() bool bV15Profile,bV151Shadow;
var int V151Phase;
var() int V152WheelMode;
var() bool bV153WheelShadow,bV154Active;var() int V154Mask;var int V155ArchMode;
var bool bV158Recorder,bV158Sample,bV158Manual;
var int V158Head,V158Size,V158Post,V158Events,V158Cooldown,V158Stall,V158Slot,V158Seq;
var int V158RowCount[60],V158WheelCount[60],V158GuardBefore,V158HullBefore,V158CCDBefore,V158RightBefore;
var float V158RawLength[6];
var transient array<vector> V158Data;
var transient array<string> V158VolumeLines,V159ImpulseLines,V159LegacyLines;var int V159ImpulseCount[60],V159LegacyCount[60];
var int V158VolumeCount[60];
var vector V158ActiveResult,V158HullResult,V158CCDResult;
var string V158Frame[60],V158StateLines[360],V158WheelLines[360],V158Rows[960];

var int V157Mask,V157StillSteps,V157RunSteps,V157Cooldown,V157Attempts,V157Success,V157Abort,V157PitchEvents;
var bool bV157Righting;
var float V157StartZ,V157PeakNose;
var vector V157FlipAxis;
var transient array<vector> V154Specs,V154Lengths,V154SupportNormals;
var int V154Bad,V154HullApplied,V154CCDApplied;
var float V154PeakUU;
var int V153Samples,V153Bad,V153Touched,V153Unknown,V153Tested,V153MeshCandidates,V153TerrainCandidates;
var float V153PeakUU;
var vector V153Counts;
var int V153MoverContacts;
var int V152Compared,V152Mismatch,V152ActorMismatch,V152PointMismatch,V152NormalMismatch,V152Fallback;
var transient array<Actor> V152BatchHit;
var transient array<vector> V152BatchP,V152BatchN;
var bool bV15Started;
var int V15TraceCount[5],V15NextReport;
var float V15TraceSec[5],V15PostSec;
var int LastEngineSoundPitch;var bool bV182Unavailable,bV183Unavailable;var float V183RPM;var Sound V183Loop;
var bool bManualOccupancy;
var() bool bStandaloneVehicle;
var() vector DriverSeatOffsetUU;
var() bool bKeepWreck; var bool bWreckSettled,bWreckVisual; var float WreckAge,WreckStillTime,WreckVisualStart; var HB2WreckFire WreckFire[3]; var HB2WreckSmoke WreckSmoke[3]; var HB2WreckEmbers WreckEmbers[3];
var byte MountEngineState;
var float MountEngineUntil;
var() float WheelSlipStiffnessNspm, WheelBearingDampingNms, WheelBrakeTorqueNm;
// Heavy Pawn contacts feed Core3D; soft contacts and tread damage stay in the pawn layer.
// Keep pawns out of world and suspension Trace masks.
var() bool bPawnCrushEnabled;
var() float CrushEnterMps;
var() float CrushRefMps;
var() float CrushDamageAtRef;
var() float CrushDamageMaxMult;
var() float CrushCooldownSec;
var() float CrushSearchPaddingUU;
var HB2Driver CrushDriver;
var HB2ExternalSeat ExternalSeat;
var Pawn PawnContact;
var HB2PawnCollisionManager PawnCollisionManager;
var() bool bPawnBlockingEnabled,bPawnSolverContactsEnabled,bWheelPawnContactEnabled,bUnderbodyCrushEnabled;
var() float PawnSolverMinMass,WheelCrushDPS,UnderbodyCrushDPS,UnderbodyDepthUU;
var() bool bCarcassCrushEnabled;
var() float CarcassCrushMinMps,CarcassCrushInstantMps,CarcassCrushDPS;
var vector PawnContactNormal, PawnContactCenterUU, PawnContactPointUU;
var float PawnContactTime, PawnContactDepthUU, PawnContactClosingMps;
var Actor CrushCooldownPawn[8];
var float CrushCooldownUntil[8];
var float NextCrushLogTime;
var float LastCrushDamage;
var float LastCrushClosingMps;
// Pairwise anti-roll couples through the Core3D impulse API.
var() bool bAntiRollEnabled;
var() float FrontAntiRollNpm, RearAntiRollNpm;
var() float AntiRollDampingNs, AntiRollMaxForceN;
// Peak longitudinal demand at rest. Heavy off-road taper: DesiredDriveAccel
// falls toward DriverAccelMinFrac*peak by DriverAccelFadeSpeedMps. Does not
// raise TireMu or change suspension springs.
var() float DriverAccelFadeSpeedMps;
var() float DriverAccelMinFrac;
var float LastDesiredDriveAccelMps2;
var string LastCoastMode;
var float LastLoadSumN;
var float LastRollImpulseNs;
var float LastEngineImpulseNs;
var float LastBrakeImpulseNs;
var float LastAeroImpulseNs;
var float LastThrottleImpulseNs;
var float LastTangentSpeedMps;
var int LastCoastGroundWheels;

// P2.0 tire MVP. "p1_direct" keeps COM gas + yaw couple. "p2_tires" uses
// four contact-point forces and no yaw regulator. No Pacejka, gearbox or
// wheel spin. Core3D is unchanged; impulses go through NativeApplyImpulseAtPoint.
var() string ControlProfile;
var() float TireMu;
var() float MaxSteerRad;
var() float TireLateralSlipCoeff;
var() float MaxCorneringAccelMps2, HighSpeedCorneringAccelMps2;
var() float TireContactRiseTime;
var float TireContactBlend[6];
var float LastTireN[6];
var float LastTireVLong[6];
var float LastTireVLat[6];
var float LastTireSlipAngleRad[6];
var float LastTireFx[6];
var float LastTireFy[6];
var float LastTireCapN[6];
var float LastTireMuUtil[6];
var string LastTireSource[6];
var int LastTireActiveCount;
var int LastTireImpulseFail;
var float LastTireMaxMuUtil;
var float NextTireLogTime;
var float LastEffectiveSteerRad;
var bool bMeasureTireYaw;
var float LastFrontTireYawNm, LastRearTireYawNm;
var float LastBodyLateralSpeedMps;
var float LastRollRateRadps;
var float LastYawRateRadps;
var float PrevTireForceMagN[6];
var float MaxTireForceDeltaN[6];
var byte PrevTireForceActive[6];
var float MaxTireRecontactForceN[6];

// P1.3 chassis-contact telemetry. Estimates J from measured ???????????v; with
// suspension enabled that ???????????v also includes spring/damper forces.
var vector LastSurfacePointUU;
var vector LastApplyPointUU;
var vector LastContactNormal;
var vector LastContactRUU;
var float LastRxNLenUU;
var string LastChassisContactMode;
var vector P13OmegaPre, P13OmegaPost, P13VelPreM, P13VelPostM;
var int P13ContactLogCount;
var float NextP13LogTime;
var bool bP13HSLatch;
var float P13HSLatchedOmega;
var float P13HSLatchedUnique;
var float LastSweepHitTime;
var vector LastToiUU;
var vector LastProposedUU;
var string LastCornerSepProposed;
var string LastCornerSepToi;
var int LastManifoldAdded;
var int LastFeatureBase;
var int P13CLogCount;
var int LastSimSubIndex;
var float LastStepDt;
var string P13CTag;

var int NetSnapshotSeq,NetInputAck,NetLastRendered;
var float NetSnapshotTime,NetNextSnapshot;
var vector NetPosition,NetVelocity;
var float NetAngX,NetAngY,NetAngZ,NetQuatX,NetQuatY,NetQuatZ;
var float NetQuatW,NetSteerRad;
var rotator NetOrientation;
var float NetWheelLength[6],NetWheelSpin[6];
var bool bNetVisualReady;
struct HBNetFrame
{
 var int Seq,Ack;
 var float Stamp,QW,Steer;
 var vector Pos,Vel,Q;
 var float Length[6],Spin[6];
};
var HBNetFrame NetFrames[8];
var int NetFrameCount,NetFrameHead;
var float NetPlayback,NetLastArrival;
var bool bNetOwnerPrediction;
var float NetLocalGas,NetLocalBrake,NetLocalSteer;
var int NetLocalSeq;
var vector NetCorrection;
var bool bNetRenderInitialized;



var float NetRenderedSteer;
replication
{
 reliable if(Role==ROLE_Authority) ChassisHalfUU,ChassisProfile,WheelCount,ArmorHP,bArmorDestroyed,V155ArchMode;
 unreliable if(Role==ROLE_Authority) NetPosition,NetVelocity,NetOrientation,NetAngX,NetAngY,NetAngZ,NetQuatW,NetQuatX,NetQuatY,NetQuatZ,NetSteerRad,NetWheelLength,NetWheelSpin,NetInputAck,NetSnapshotTime,NetSnapshotSeq,LastGas,LastSteer,LastBrake,EngineRPM,ForwardGear;
}



/* Only the firing vehicle and its own collision proxies are ignored. */
simulated function bool OwnShotActor(Actor Other)
{
 if(Other==None)return False;
 if(Other==Self || Other.Owner==Self || Other==CrushDriver)return True;
 if(ExternalSeat!=None && Other==ExternalSeat.Driver)return True;
 if(HB2ArmorTarget(Other)!=None && HB2ArmorTarget(Other).Vehicle==Self)return True;
 return False;
}
simulated function bool UsesSplitBulldog(){return False;}
simulated function float WheelHalfWidthUU(int I){if(UsesSplitBulldog())return 47.6568;return 0.4*WheelRadiusUU[I];}
simulated function ApplyWheelSet(
	vector FL, vector FR, vector RL, vector RR,
	float RestUU, float MinUU, float MaxUU, float RadiusUU,
	float SpringNpm, float DampC, float DampR, float BumpNpm)
{
	local int i;
	SuspensionAttachmentUU[0] = FL;
	SuspensionAttachmentUU[1] = FR;
	SuspensionAttachmentUU[2] = RL;
	SuspensionAttachmentUU[3] = RR;
	for (i = 0; i < WheelCount; ++i)
	{
		SuspensionAxisBody[i] = vect(0,0,-1);
		SuspensionRestUU[i] = RestUU;
		SuspensionMinUU[i] = MinUU;
		SuspensionMaxUU[i] = MaxUU;
		WheelRadiusUU[i] = RadiusUU;
		SuspensionSpringNpm[i] = SpringNpm;
		SuspensionDamperCompressionNspm[i] = DampC;
		SuspensionDamperReboundNspm[i] = DampR;
		SuspensionBumpStopNpm[i] = BumpNpm;
		SuspensionMinNormalAlignment[i] = 0.200;
	}
}

simulated function ApplyLegacyCubeProfile()
{
	local vector FL, FR, RL, RR;
	WheelCount=4;
 ChassisProfile = "legacy_cube";
	MassKg = 200;
	ChassisHalfUU.X = 24.0;
	ChassisHalfUU.Y = 24.0;
	ChassisHalfUU.Z = 24.0;
	HalfExtentUU = 24;
	FaceNeighborSepUU = 24;
	AeroDragNsp2 = 0.300;
	FL.X = 28.875; FL.Y = -19.950; FL.Z = -10.500;
	FR.X = 28.875; FR.Y = 19.950; FR.Z = -10.500;
	RL.X = -28.875; RL.Y = -19.950; RL.Z = -10.500;
	RR.X = -28.875; RR.Y = 19.950; RR.Z = -10.500;
	ApplyWheelSet(FL, FR, RL, RR,
		28.875, 7.875, 36.750, 11.550,
		3000.000, 700.000, 900.000, 30000.000);
	SetCollisionSize(24, 24);
}

simulated function ApplyP15VehicleProfile()
{
	local vector FL, FR, RL, RR;
	WheelCount=4;
 ChassisProfile = "p15_vehicle";
	MassKg = 2000;
	ChassisHalfUU.X = 118.0;
	ChassisHalfUU.Y = 52.5;
	ChassisHalfUU.Z = 31.5;
	HalfExtentUU = 118;
	FaceNeighborSepUU = 24;
	AeroDragNsp2 = 0.850;
	// Original Bulldog WheelOffset scaled by the same uniform factor as the
	// 236 UU body mesh.  Z is the spring attachment; at static Leq it puts
	// the axle at -41.562 UU, matching the source wheel arch.
	FL.X = 59.168; FL.Y = -56.442; FL.Z = -14.045;
	FR.X = 59.168; FR.Y = 56.442; FR.Z = -14.045;
	RL.X = -71.514; RL.Y = -56.442; RL.Z = -14.045;
	RR.X = -71.514; RR.Y = 56.442; RR.Z = -14.045;
	ApplyWheelSet(FL, FR, RL, RR,
		36.100, 15.100, 46.100, 32.839,
		30000.000, 7000.000, 9000.000, 300000.000);
	SetCollisionSize(118, 31.5);
}

simulated function ApplySixWheelProfile()
{ local vector FL,FR,RL,RR;
 ApplyP15VehicleProfile();
 WheelCount=6;
 MassKg=3000;
 ChassisHalfUU.X=ChassisHalfUU.X*1.5;
 HalfExtentUU=ChassisHalfUU.X;
 FL=SuspensionAttachmentUU[0];FR=SuspensionAttachmentUU[1];
 RL=SuspensionAttachmentUU[2];RR=SuspensionAttachmentUU[3];
 FL.X*=1.5;FR.X*=1.5;RL.X*=1.5;RR.X*=1.5;
 ApplyWheelSet(FL,FR,RL,RR,36.1,15.1,46.1,32.839,30000,7000,9000,300000);
 SuspensionAttachmentUU[4]=(FL+RL)*0.5;
 SuspensionAttachmentUU[5]=(FR+RR)*0.5;
 SetCollisionSize(ChassisHalfUU.X,ChassisHalfUU.Z);}
function ApplyChassisProfileFromGame()
{
	local HB2TestGame G;
	G = HB2TestGame(Level.Game);
 if(G!=None && G.bSixWheel) { ApplySixWheelProfile(); ControlProfile="p2_tires"; return; }
	if (G != None && (G.bP2 || G.bP21 || G.bP22 || G.bP23 || G.bP24 || G.bP25a))
	{
		ApplyP15VehicleProfile();
		ControlProfile = "p2_tires";
		return;
	}
	if (G != None && !G.bP15 && (G.bP0 || G.bP1))
	{
		ApplyLegacyCubeProfile();
		ControlProfile = "p1_direct";
		return;
	}
	ApplyP15VehicleProfile();
	if (G != None && (G.bP0 || G.bP1))
		ControlProfile = "p1_direct";
	else
		ControlProfile = "p2_tires";
}

function vector ChassisAABBProxyUU()
{
	local vector X, Y, Z, E;
	if (ChassisProfile == "legacy_cube")
	{
		E.X = ChassisHalfUU.X;
		E.Y = ChassisHalfUU.Y;
		E.Z = ChassisHalfUU.Z;
		return E;
	}
	GetAxes(Rotation, X, Y, Z);
	E.X = Abs(X.X) * ChassisHalfUU.X + Abs(Y.X) * ChassisHalfUU.Y + Abs(Z.X) * ChassisHalfUU.Z;
	E.Y = Abs(X.Y) * ChassisHalfUU.X + Abs(Y.Y) * ChassisHalfUU.Y + Abs(Z.Y) * ChassisHalfUU.Z;
	E.Z = Abs(X.Z) * ChassisHalfUU.X + Abs(Y.Z) * ChassisHalfUU.Y + Abs(Z.Z) * ChassisHalfUU.Z;
	return E;
}

function float BoxInertiaKgM2(int Axis)
{
	local float Hx, Hy, Hz;
	Hx = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.X);
	Hy = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Y);
	Hz = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Z);
	if (Axis == 0)
		return MassKg * (Hy * Hy + Hz * Hz) / 3.0;
	if (Axis == 1)
		return MassKg * (Hx * Hx + Hz * Hz) / 3.0;
	return MassKg * (Hx * Hx + Hy * Hy) / 3.0;
}

function float GroundClearanceUU()
{
	return ChassisSpawnHeightUU() - ChassisHalfUU.Z;
}

function float ChassisSpawnHeightUU()
{
	local float Leq;
	Leq = SuspensionRestUU[0]
		- class'HB2WorldQuery'.static.MToUU(
			MassKg * 9.81 / (float(WheelCount) * SuspensionSpringNpm[0]));
	return -SuspensionAttachmentUU[0].Z + Leq + WheelRadiusUU[0];
}

function LogVisVersusPhysics()
{
	local vector PhysSize, VisSize, Over;
	if (Vis == None || !Vis.bMeshMeasured)
		return;
	PhysSize.X = 2.0 * ChassisHalfUU.X;
	PhysSize.Y = 2.0 * ChassisHalfUU.Y;
	PhysSize.Z = 2.0 * ChassisHalfUU.Z;
	VisSize = Vis.MeshLocalSize;
	Over = (VisSize - PhysSize) * 0.5;
	Log("HB2_P15_BOUNDS physOBB="$PhysSize$" visAABB="$VisSize
		$" overhangHalfUU="$Over$" mesh="$Vis.MeshName
		$" drawScale="$Vis.DrawScale$" prePivot="$Vis.PrePivot
		$" note=visual_overhang_is_not_chassis_penetration");
}

function color DebugColor(byte R, byte G, byte B)
{
	local color C;
	C.R = R; C.G = G; C.B = B;
	return C;
}

function DrawDebugEdge(Canvas C, vector A, vector B, color Col)
{
	if (C != None)
		C.Draw3DLine(Col, A, B);
}

function DrawChassisDebug(Canvas C)
{
	local vector X, Y, Z, P0, P1, P2, P3, P4, P5, P6, P7;
	local vector Attach, Hit, Axis;
	local color ColOBB, ColVis, ColSus, ColHit, ColContact;
	local int i;
	local float Hx, Hy, Hz;

	if (C == None)
		return;
	GetAxes(Rotation, X, Y, Z);
	Hx = ChassisHalfUU.X; Hy = ChassisHalfUU.Y; Hz = ChassisHalfUU.Z;
	P0 = Location + X*Hx + Y*Hy + Z*Hz;
	P1 = Location + X*Hx + Y*Hy - Z*Hz;
	P2 = Location + X*Hx - Y*Hy + Z*Hz;
	P3 = Location + X*Hx - Y*Hy - Z*Hz;
	P4 = Location - X*Hx + Y*Hy + Z*Hz;
	P5 = Location - X*Hx + Y*Hy - Z*Hz;
	P6 = Location - X*Hx - Y*Hy + Z*Hz;
	P7 = Location - X*Hx - Y*Hy - Z*Hz;
	ColOBB = DebugColor(0, 220, 255);
	DrawDebugEdge(C, P0, P1, ColOBB);
	DrawDebugEdge(C, P1, P3, ColOBB);
	DrawDebugEdge(C, P3, P2, ColOBB);
	DrawDebugEdge(C, P2, P0, ColOBB);
	DrawDebugEdge(C, P4, P5, ColOBB);
	DrawDebugEdge(C, P5, P7, ColOBB);
	DrawDebugEdge(C, P7, P6, ColOBB);
	DrawDebugEdge(C, P6, P4, ColOBB);
	DrawDebugEdge(C, P0, P4, ColOBB);
	DrawDebugEdge(C, P1, P5, ColOBB);
	DrawDebugEdge(C, P2, P6, ColOBB);
	DrawDebugEdge(C, P3, P7, ColOBB);
	DrawDebugEdge(C, Location, Location + X * (Hx + 28), DebugColor(255, 80, 80));
	DrawDebugEdge(C, Location, Location - X * (Hx + 18), DebugColor(80, 80, 255));

	if (Vis != None && Vis.bMeshMeasured)
	{
		Hx = 0.5 * Vis.MeshLocalSize.X;
		Hy = 0.5 * Vis.MeshLocalSize.Y;
		Hz = 0.5 * Vis.MeshLocalSize.Z;
		P0 = Location + X*Hx + Y*Hy + Z*Hz;
		P1 = Location + X*Hx + Y*Hy - Z*Hz;
		P2 = Location + X*Hx - Y*Hy + Z*Hz;
		P3 = Location + X*Hx - Y*Hy - Z*Hz;
		P4 = Location - X*Hx + Y*Hy + Z*Hz;
		P5 = Location - X*Hx + Y*Hy - Z*Hz;
		P6 = Location - X*Hx - Y*Hy + Z*Hz;
		P7 = Location - X*Hx - Y*Hy - Z*Hz;
		ColVis = DebugColor(255, 160, 0);
		DrawDebugEdge(C, P0, P1, ColVis);
		DrawDebugEdge(C, P1, P3, ColVis);
		DrawDebugEdge(C, P3, P2, ColVis);
		DrawDebugEdge(C, P2, P0, ColVis);
		DrawDebugEdge(C, P4, P5, ColVis);
		DrawDebugEdge(C, P5, P7, ColVis);
		DrawDebugEdge(C, P7, P6, ColVis);
		DrawDebugEdge(C, P6, P4, ColVis);
		DrawDebugEdge(C, P0, P4, ColVis);
		DrawDebugEdge(C, P1, P5, ColVis);
		DrawDebugEdge(C, P2, P6, ColVis);
		DrawDebugEdge(C, P3, P7, ColVis);
	}

	ColSus = DebugColor(80, 255, 80);
	ColHit = DebugColor(255, 255, 0);
	for (i = 0; i < WheelCount; ++i)
	{
		Attach = Location
			+ X * SuspensionAttachmentUU[i].X
			+ Y * SuspensionAttachmentUU[i].Y
			+ Z * SuspensionAttachmentUU[i].Z;
		Axis = X * SuspensionAxisBody[i].X
			+ Y * SuspensionAxisBody[i].Y
			+ Z * SuspensionAxisBody[i].Z;
		DrawDebugEdge(C, Attach, Attach + Axis * SuspensionMaxUU[i], ColSus);
		if (PrevWheelHadContact[i] == 1 && VSize(LastWheelHitUU[i]) > 1)
		{
			Hit = LastWheelHitUU[i];
			DrawDebugEdge(C, Attach, Hit, ColHit);
		}
	}

	if (ContactCount > 0 && VSize(LastApplyPointUU) > 1)
	{
		ColContact = DebugColor(255, 40, 40);
		DrawDebugEdge(C, LastApplyPointUU, LastApplyPointUU + LastContactNormal * 28, ColContact);
		DrawDebugEdge(C, Location, LastApplyPointUU, ColContact);
	}
}

simulated function float WheelLengthUUAt(int i)
{
	if (LastWheelLengthUU[i] > 0.5)
		return LastWheelLengthUU[i];
	return SuspensionRestUU[i];
}

simulated function float V155HardMinUU(int I)
{ return SuspensionMinUU[I]; }
simulated function float V155SoftMinUU(int I)
{ return SuspensionMinUU[I]; }
simulated function float VisualWheelLengthUUAt(int I)
{
 local float L;
 L=WheelLengthUUAt(I);
 if(!bV137VisualTravel || ChassisProfile!="p15_vehicle")return L;
 // A zero length is valid during full jounce, not a missing sample.
 if(PrevWheelHadContact[I]!=0 || (Role!=ROLE_Authority && NetFrameCount>0))
  L=LastWheelLengthUU[I];
 if(V155ArchMode>0)
  return FClamp(L,V155HardMinUU(I),SuspensionMaxUU[I]);
 return FClamp(L,SuspensionMinUU[I],SuspensionMaxUU[I]);
}
function ResolveVisualWheelsEnabled()
{
	local HB2TestGame G;
	G = HB2TestGame(Level.Game);
	bVisualWheelsEnabled = True;
	if (Level.NetMode == NM_DedicatedServer)
		bVisualWheelsEnabled = False;
	if (ChassisProfile != "p15_vehicle")
		bVisualWheelsEnabled = False;
	if (G != None)
	{
		if (G.bP0 || G.bP1 || G.bP2 || G.bP21 || G.bP22 || G.bP23)
			bVisualWheelsEnabled = False;
		if (G.bNoWheels)
			bVisualWheelsEnabled = False;
		if (G.bForceWheels && ChassisProfile == "p15_vehicle"
			&& Level.NetMode != NM_DedicatedServer)
			bVisualWheelsEnabled = True;
	}
}

simulated function DestroyVisualWheels()
{
	local int i;
	for (i = 0; i < WheelCount; ++i)
	{
		if (VisWheels[i] != None)
		{
			VisWheels[i].Destroy();
			VisWheels[i] = None;
		}
		WheelSpinRad[i] = 0;
	}
}

simulated function SpawnVisualWheels()
{
	local int i;
	local bool bRight;

	DestroyVisualWheels();
	if (!bVisualWheelsEnabled || ChassisProfile != "p15_vehicle")
		return;
	for (i = 0; i < WheelCount; ++i)
	{
		bRight = ((i%2)==1);
		VisWheels[i] = Spawn(class'HB2Vis',,, Location, Rotation);
		if (VisWheels[i] == None)
		{
			Warn("HB2: visual wheel spawn failed i="$i);
			continue;
		}
		if (!VisWheels[i].ApplyWheelVisual(bRight, WheelRadiusUU[i]))
		{
			Warn("HB2: Bulldog wheel mesh missing i="$i$" right="$bRight);
			VisWheels[i].Destroy();
			VisWheels[i] = None;
			continue;
		}
	}
	Log("HB2_VIS_WHEELS spawned body="$Vis.MeshName
		$" bodyHasSeparateWheels=True using=HB227BulldogWheel/WheelR"
		$" scale0="$VisWheels[0].DrawScale$" physRadius="$WheelRadiusUU[0]
		$" note=body_mesh_is_chassis_only_no_double_wheels");
	UpdateVisualWheels();
}

function bool ModernVehicleProfileActive()
{
    local HB2TestGame G;
    G = HB2TestGame(Level.Game);
    return ChassisProfile == "p15_vehicle"
        && ControlProfile == "p2_tires"
        && (G == None || !(G.bP0 || G.bP1 || G.bP2 || G.bP21
            || G.bP22 || G.bP23 || G.bP24 || G.bP25a || G.bP26a));
}

function bool ModernTorqueDriveActive()
{
    return bTorque4WDEnabled && ModernVehicleProfileActive();
}

function float V180ForwardRatio(int Gear)
{
 local float R;
 switch(Gear)
 {
  case 1:R=11.4;break;
  case 2:R=8.7;break;
  case 3:R=6.65;break;
  case 4:R=5.1;break;
  case 5:R=3.95;break;
  default:R=3.05;break;
 }
 // Six-wheel carrier reaches top gear within its lower road limit.
 if(WheelCount==6)R*=1.142857;
 return R;
}
function float CurrentTransmissionRatio()
{
    if(V171Enabled())
    {
        if(LastEngagedDirection<0)return ReverseGearRatio*1.65;
        return V180ForwardRatio(ForwardGear);
    }
    if (LastGas < -0.05)return ReverseGearRatio;
    if (ForwardGear <= 1)
        return GearRatio1;
    if (ForwardGear == 2)
        return GearRatio2;
    if (ForwardGear == 3)
        return GearRatio3;
    return GearRatio4;
}

function float DieselTorqueAtRPM(float RPM)
{
    // Nm: idle torque, broad diesel plateau, soft fade and RPM limiter.
    if (RPM >= EngineRedlineRPM)
        return 0;
    if (RPM < 1200.0)
        return EnginePeakTorqueNm * 0.72;
    if (RPM < 2300.0)
        return EnginePeakTorqueNm * (0.72 + 0.28 * (RPM - 1200.0) / 1100.0);
    if (RPM < 2850.0)
        return EnginePeakTorqueNm * (1.0 - 0.20 * (RPM - 2300.0) / 550.0);
    return EnginePeakTorqueNm * 0.80 * FClamp(
        (EngineRedlineRPM - RPM) / FMax(1.0, EngineRedlineRPM - 2850.0), 0.0, 1.0);
}

/* Hellbender-style acoustic shaft: derive revs from solved driven wheels
 * and the selected transmission ratio. Independent of throttle and
 * torque-model clutch RPM. UE1 sample pitch needs its own calibration. */
function float V181AudioShaftRPM()
{
 local int I;
 local float MeanOmega,Ratio,Sign;
 Sign=1;if(LastEngagedDirection<0)Sign=-1;
 Ratio=CurrentTransmissionRatio();
 for(I=0;I<WheelCount;I++)
  MeanOmega+=WheelOmegaRadps[I]*Sign;
 return FClamp(MeanOmega*9.5492966*Ratio*FinalDriveRatio/FMax(1,WheelCount),0,EngineRedlineRPM);
}
function bool V182AudioEnabled()
{ return False; }
function V182StopMixer()
{ /* Optional game audio omitted from public physics source. */ }
function bool V183Enabled()
{ return False; }
function bool V183Mix(float DT)
{ return False; }
function V182MixAudio(float DT)
{ /* Optional game audio omitted from public physics source. */ }
function UpdateEngineAudio()
{
    local int PitchNow;
    if (!ModernVehicleProfileActive() || V183Enabled())
        return;
    // Engine1 ambient loop: 64 idle, 82 near governed redline. The
    // current gearbox ratio controls EngineRPM so upshifts lower pitch.
    PitchNow = int(FClamp(64.0 + 18.0 * (EngineRPM - EngineIdleRPM)
        / FMax(1.0, EngineRedlineRPM - EngineIdleRPM), 64.0, 82.0));
    if(V171Enabled())
    {
        V181SoundRPM=V181AudioShaftRPM();
        // 48 at rest, roughly 112 at a 2450 RPM upshift.
        // Match the existing Armadillo sample, not the UT2004 PRV sample.
        PitchNow=int(FClamp(48+0.026*V181SoundRPM,48,128));
    }
    if (PitchNow != LastEngineSoundPitch)
    {
        SoundPitch = PitchNow;
        LastEngineSoundPitch = PitchNow;
    }
}

function float DriveContactSpeed(int I, vector Forward, float FallbackSpeed)
{
    local vector N,Dir,P,V;
    local float Steer;
    if(!WheelTireActive(I)) return FallbackSpeed;
    N=Normal(LastWheelNormal[I]);
    if(I<2){Steer=EffectiveSteerRad();if(bV143Steering)Steer=V14WheelSteer(I,Steer);}
    Dir=SteerLongDir(Forward,N,Steer);
    if(VSize(Dir)<0.05) return FallbackSpeed;
    P=class'HB2WorldQuery'.static.UUToMVec(LastWheelHitUU[I]);
    V=PointVelocityMps(P)-ContactSurfaceVelocityMps(LastWheelHitActor[I],LastWheelHitUU[I]);
    return V Dot Dir;
}
function UpdateTorque4WD(float DT,optional bool bUnified)
{
    local int i, RequestedDirection;
    local float MeanOmega, Ratio, Demand, TotalTorqueNm, ShaftRPM, SignedRoad, LegacyScale, NewScale;
    local float V, DragNm, BrakeNm, StepDelta, ForwardSpeed, OldRatio, RoadLimit, LaunchRPM, RoadRPM, ShiftFactor; local int OldGear;
    local float TargetRPM, Response, Inertia, WeightSum, RadiusM, RoadOmega, Omega, Slip, Load, Budget, Granted; local float Weight[6], TorqueCap[6], RoadW[6]; local int DrivenCount, Pass;
    local vector Vel, Fwd, Right, Up;

    if (DT <= 0 || !ModernTorqueDriveActive())
        return;
    if (ForwardGear < 1 || (!bUnified && ForwardGear > 4) || (bUnified && ForwardGear > 6))
        ForwardGear = 1;

    // Distinguish true neutral from the forward and reverse transmissions.
    // Never infer engine RPM from the absolute speed of free-spinning tyres:
    // that previously produced RPM=4594 at zero gas and near-zero road speed.
    RequestedDirection = 0;
    if (LastGas > 0.05)
        RequestedDirection = 1;
    else if (LastGas < -0.05)
        RequestedDirection = -1;

    // Opposite pedal is a service brake until longitudinal speed is near zero.
    // Keep the selected gear while braking, including during zero throttle.
    V180DirectionBrake=0;
    if(bUnified)
    {

        if(Core!=None)
        {
            GetAxes(Rotation,Fwd,Right,Up);
            Vel.X=Core.OutVelX_mps;Vel.Y=Core.OutVelY_mps;Vel.Z=Core.OutVelZ_mps;
            ForwardSpeed=Vel Dot Fwd;
        }
        if(RequestedDirection*ForwardSpeed < -0.30)
        {
            V180DirectionBrake=Abs(LastGas);
            if(LastEngagedDirection==0)
            {
                if(ForwardSpeed>0)LastEngagedDirection=1;else LastEngagedDirection=-1;
            }
            RequestedDirection=0;
        }
    }
    if (GearShiftCooldownSec > 0)
        GearShiftCooldownSec = FMax(0.0, GearShiftCooldownSec - DT);
    if (RequestedDirection != 0 && LastEngagedDirection != RequestedDirection)
    {
        // Switching F<->R always starts in first or reverse, never 4th.
        ForwardGear = 1;
        GearShiftCooldownSec = 0.40;
    }
    DriveDirection = RequestedDirection;
    if (RequestedDirection != 0)
        LastEngagedDirection = RequestedDirection;

    Demand = FClamp(Abs(LastGas), 0.0, 1.0);
    if(bUnified && (RequestedDirection==0 || LastBrake>0.05))Demand=0;
    // Shift thresholds follow the actual road speed, not an unloaded
    // wheel's overspeed (which previously jumped straight to 4th at 3km/h).
    ForwardSpeed = 0;
    if (Core != None)
    {
        GetAxes(Rotation, Fwd, Right, Up);
        Vel.X = Core.OutVelX_mps;
        Vel.Y = Core.OutVelY_mps;
        Vel.Z = Core.OutVelZ_mps;
        ForwardSpeed = Vel Dot Fwd;
    }
    Ratio = CurrentTransmissionRatio();
    MeanOmega = 0;
    if (RequestedDirection != 0)
    {
        for (i = 0; i < WheelCount; ++i)
        {
            if (!WheelTireActive(i)) continue;
            RadiusM=FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]));
            RoadOmega=FMax(0.0,DriveContactSpeed(i,Fwd,ForwardSpeed)*RequestedDirection)/RadiusM;
            Omega=FMax(0.0,WheelOmegaRadps[i]*RequestedDirection);
            MeanOmega+=FMin(Omega,RoadOmega+1.5/RadiusM);
            DrivenCount++;
        }
        if(DrivenCount>0) MeanOmega/=float(DrivenCount);
        else MeanOmega=FMax(0.0,ForwardSpeed*RequestedDirection)/FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[0]));
    }
    ShaftRPM = MeanOmega * 9.5492966 * Ratio * FinalDriveRatio;
    OldGear=ForwardGear; OldRatio=Ratio;
    if(bUnified)
    {
        // Six forward gears, road speed and shaft RPM hysteresis.
        if((RequestedDirection>0 || (RequestedDirection==0 && LastEngagedDirection>=0)) && GearShiftCooldownSec<=0)
        {
            RoadRPM=FMax(0,ForwardSpeed)*9.5492966*Ratio*FinalDriveRatio/FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[0]));
            if(ForwardGear<6 && V180DirectionBrake<=0 && RoadRPM>2300+150*Demand)
                ForwardGear++;
            else if(ForwardGear>1 && RoadRPM<1450+200*Demand)
                ForwardGear--;
            if(ForwardGear!=OldGear)
            {
                Ratio=CurrentTransmissionRatio();
                if(Abs(ForwardSpeed)<0.3 && Demand<=0.05)EngineRPM=EngineIdleRPM;
                else EngineRPM=FClamp(EngineRPM*Ratio/FMax(0.01,OldRatio),EngineIdleRPM,EngineRedlineRPM);
                GearShiftCooldownSec=0.36;

                Log("V180_SHIFT body="$Self$" from="$OldGear$" to="$ForwardGear$" rpm="$EngineRPM$" kmh="$ForwardSpeed*3.6);
            }
        }
        // Clutch slip only near standstill; at road speed engine follows shaft.
        RoadRPM=Abs(ForwardSpeed)*9.5492966*Ratio*FinalDriveRatio/FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[0]));
        LaunchRPM=EngineIdleRPM+1250*Demand*FClamp((3.0-Abs(ForwardSpeed))/3.0,0,1);
        TargetRPM=FMax(LaunchRPM,RoadRPM);
        if(Abs(ForwardSpeed)<0.3 && RequestedDirection==0)TargetRPM=EngineIdleRPM;
    }
    else
    {

    // Only forward gears shift. Reverse is a dedicated fixed ratio;
    // shifting is inhibited during the direction-change clutch interval.
    if (RequestedDirection == 1 && Demand>0.70 && ForwardGear>1 && ForwardSpeed<3.8) { ForwardGear=1; GearShiftCooldownSec=0.25; Ratio=CurrentTransmissionRatio(); ShaftRPM=MeanOmega*9.5492966*Ratio*FinalDriveRatio; } else if (RequestedDirection == 1 && GearShiftCooldownSec <= 0.0)
    {
        if ((ForwardGear == 1 && ForwardSpeed > 5.3 + 0.5*Demand)
            || (ForwardGear == 2 && ForwardSpeed > 7.9 + 0.4*Demand)
            || (ForwardGear == 3 && ForwardSpeed > 10.4 + 0.3*Demand))
        {
            ForwardGear++;
            GearShiftCooldownSec = 0.45;
        }
        else if ((ForwardGear == 4 && ForwardSpeed < 8.9 + 0.6*Demand)
            || (ForwardGear == 3 && ForwardSpeed < 6.4 + 0.7*Demand)
            || (ForwardGear == 2 && ForwardSpeed < 3.8 + 0.8*Demand))
        {
            ForwardGear--;
            GearShiftCooldownSec = 0.45;
        }
        Ratio = CurrentTransmissionRatio();
        ShaftRPM = MeanOmega * 9.5492966 * Ratio * FinalDriveRatio;
    }

    // Neutral disengages the engine from the wheel shaft. Under power,
    // a slipping clutch allows launch RPM before the vehicle starts moving.
    TargetRPM = EngineIdleRPM;
    if (RequestedDirection != 0)
        TargetRPM = FMax(EngineIdleRPM + 1250.0 * Demand,
            FMin(EngineRedlineRPM, ShaftRPM));
    }
    TargetRPM = FClamp(TargetRPM, EngineIdleRPM, EngineRedlineRPM);
    Response = FClamp(DT * 3.5, 0.0, 1.0);
    EngineRPM += (TargetRPM - EngineRPM) * Response;
    EngineRPM = FClamp(EngineRPM, EngineIdleRPM, EngineRedlineRPM);

    if(bUnified)
    {
        RoadLimit=V179RoadLimit();
        if(RequestedDirection<0)RoadLimit=2.5;
        Demand*=FClamp((RoadLimit-ForwardSpeed*RequestedDirection)/0.75,0,1);
        // Brief clutch opening on shift; direction change also uses cooldown.
        ShiftFactor=FClamp((0.42-GearShiftCooldownSec)/0.22,0.25,1);
        Demand*=ShiftFactor;
    }
    else if (RequestedDirection == 1 && Core != None)
        Demand *= FClamp((MaxRoadSpeedMps - ForwardSpeed) / 0.75, 0.0, 1.0);

    // No throttle means precisely zero delivered axle torque. Free-spinning
    // wheels can still decelerate through bearings or through real contact.
    TotalTorqueNm = 0;
    if (RequestedDirection != 0)
        TotalTorqueNm = DieselTorqueAtRPM(EngineRPM) * Ratio
            * FinalDriveRatio * TransmissionEfficiency * Demand
            * RequestedDirection;

    // Stop adding engine torque to unloaded tyres at shaft redline.
    // Contact and braking can still change their speed independently.
    Inertia = FMax(1.0, WheelInertiaKgM2);

    // Allocate one conserved axle torque budget across supported wheels.
    Budget=Abs(TotalTorqueNm);
    // Unified contacts deliver real tire impulses; do not retain the old
    // inflated axle budget that compensated for legacy impulse limiting.
    // Cap requested tractive force by the existing vehicle drive profile.
    if(bUnified)
        Budget=FMin(Budget,MassKg*DesiredDriveAccelMps2()*Demand*class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[0]));
    for(i=0;i < WheelCount;i++)
    {
        WheelDriveTorqueNm[i]=0;
        RadiusM=FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]));
        RoadOmega=FMax(0.0,DriveContactSpeed(i,Fwd,ForwardSpeed)*RequestedDirection)/RadiusM;
        Omega=FMax(0.0,WheelOmegaRadps[i]*RequestedDirection);
        RoadW[i]=RoadOmega; Slip=FMax(0.0,(Omega-RoadOmega)*RadiusM);
        SignedRoad=DriveContactSpeed(i,Fwd,ForwardSpeed)*RequestedDirection;
        if(WheelTireActive(i))
        {
            Load=WheelLoadAt(i)*FMax(0.15,TireContactBlend[i]);
            Weight[i]=Load*FClamp(1.0-Slip/6.0,0.05,1.0);
            LegacyScale=FClamp(1.0-(Slip-0.8)/3.2,0.0,1.0);
            NewScale=LegacyScale;
            if(bV125TractionRecovery && SignedRoad<0 && SignedRoad>-1.0 && Demand>0.5)
            {
                NewScale=Core.NativeV125TractionScale(Slip,SignedRoad,Demand);
                if(NewScale>LegacyScale+0.001)V125TractionRecovered++;
            }
            TorqueCap[i]=TireMu*Load*RadiusM*NewScale;
        }
        else
        {
            Weight[i]=0;
            TorqueCap[i]=0;
        }
    }
    for(Pass=0;Pass < WheelCount;Pass++)
    {
        WeightSum=0;
        for(i=0;i < WheelCount;i++) if(TorqueCap[i]>WheelDriveTorqueNm[i]+0.01) WeightSum+=Weight[i];
        if(WeightSum<=0.01 || Budget<=0.01) break;
        Granted=0;
        for(i=0;i < WheelCount;i++)
        {
            if(TorqueCap[i]<=WheelDriveTorqueNm[i]+0.01) continue;
            Load=FMin(TorqueCap[i]-WheelDriveTorqueNm[i],Budget*Weight[i]/WeightSum);
            WheelDriveTorqueNm[i]+=Load;
            Granted+=Load;
        }
        Budget=FMax(0.0,Budget-Granted);
    }
    for (i = 0; i < WheelCount; ++i)
    {
        WheelDriveTorqueNm[i] *= RequestedDirection;
        if(bUnified)continue;
        WheelOmegaRadps[i] += WheelDriveTorqueNm[i] * DT / Inertia;
        if(RequestedDirection!=0 && WheelTireActive(i))
        {
            // Dissipative traction brake; never reverse or accelerate a tyre.
            RadiusM=FMax(0.01,class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]));
            Slip=WheelOmegaRadps[i]*RequestedDirection-RoadW[i]-1.5/RadiusM;
            if(Slip>0)
                WheelOmegaRadps[i]-=RequestedDirection*FMin(Slip,WheelBrakeTorqueNm*0.65*DT/Inertia);
        }
        V = WheelOmegaRadps[i];
        DragNm = FMin(Abs(V) * WheelBearingDampingNms,
            Abs(V) * WheelInertiaKgM2 / DT);
        BrakeNm = FMin(LastBrake * WheelBrakeTorqueNm,
            FMax(0.0, Abs(V) * WheelInertiaKgM2 / DT - DragNm));
        StepDelta = (DragNm + BrakeNm) * DT / FMax(1.0, WheelInertiaKgM2);
        if (V > 0.0)
            WheelOmegaRadps[i] = FMax(0.0, V - StepDelta);
        else if (V < 0.0)
            WheelOmegaRadps[i] = FMin(0.0, V + StepDelta);
    }
}

function ApplyAntiRollBar(int L, int R, float StiffNpm, float DT)
{
    local vector Fwd, Right, Up, LeftP, RightP, J, W;
    local float DiffM, RollRate, FBar;
    if (Core == None || DT <= 0 || StiffNpm <= 0)
        return;
    if (PrevWheelHadContact[L] != 1 || PrevWheelHadContact[R] != 1)
        return;
    // Wheel attachment-to-ground lengths (not visual mesh contact).
    DiffM = class'HB2WorldQuery'.static.UUToM(
        LastWheelLengthUU[R] - LastWheelLengthUU[L]);
    GetAxes(Rotation, Fwd, Right, Up);
    W.X = Core.OutAngX_radps;
    W.Y = Core.OutAngY_radps;
    W.Z = Core.OutAngZ_radps;
    RollRate = W Dot Fwd;
    FBar = FClamp(StiffNpm * DiffM + AntiRollDampingNs * RollRate,
        -AntiRollMaxForceN, AntiRollMaxForceN);
    if (Abs(FBar) < 0.05)
        return;
    LeftP = Location + Fwd * SuspensionAttachmentUU[L].X
        + Right * SuspensionAttachmentUU[L].Y
        + Up * SuspensionAttachmentUU[L].Z;
    RightP = Location + Fwd * SuspensionAttachmentUU[R].X
        + Right * SuspensionAttachmentUU[R].Y
        + Up * SuspensionAttachmentUU[R].Z;
    J = Up * (FBar * DT);
    if (!Core.NativeApplyImpulseAtPoint(J.X, J.Y, J.Z,
        class'HB2WorldQuery'.static.UUToM(LeftP.X),
        class'HB2WorldQuery'.static.UUToM(LeftP.Y),
        class'HB2WorldQuery'.static.UUToM(LeftP.Z)))
        AntiRollImpulseFailureCount++;
    if (!Core.NativeApplyImpulseAtPoint(-J.X, -J.Y, -J.Z,
        class'HB2WorldQuery'.static.UUToM(RightP.X),
        class'HB2WorldQuery'.static.UUToM(RightP.Y),
        class'HB2WorldQuery'.static.UUToM(RightP.Z)))
        AntiRollImpulseFailureCount++;
    if (L == 0)
        LastAntiRollFrontN = FBar;
    else
        LastAntiRollRearN = FBar;
}

function ApplyAntiRollBars(float DT)
{
    LastAntiRollFrontN = 0;
    LastAntiRollRearN = 0;
    if (!bAntiRollEnabled || !ModernVehicleProfileActive())
        return;
    ApplyAntiRollBar(0, 1, FrontAntiRollNpm, DT);
    ApplyAntiRollBar(2, 3, RearAntiRollNpm, DT);
 if(WheelCount==6) ApplyAntiRollBar(4,5,RearAntiRollNpm*0.7,DT);
}

function AdvanceWheelSpin(float DT)
{
	local int i;
	local vector Fwd, Right, Up, Attach, Axis, Center, PointM, V, LongDir;
	local float RadiusM, SteerRad, VLong;
	if (DT <= 0 || Core == None)
		return;
	GetAxes(Rotation, Fwd, Right, Up);
	for (i = 0; i < WheelCount; ++i)
	{
		RadiusM = class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]);
		if (RadiusM < 0.001)
			continue;
		Attach = Location
			+ Fwd * SuspensionAttachmentUU[i].X
			+ Right * SuspensionAttachmentUU[i].Y
			+ Up * SuspensionAttachmentUU[i].Z;
		Axis = Fwd * SuspensionAxisBody[i].X
			+ Right * SuspensionAxisBody[i].Y
			+ Up * SuspensionAxisBody[i].Z;
		Center = Attach + Axis * WheelLengthUUAt(i);
		PointM = class'HB2WorldQuery'.static.UUToMVec(Center);
		V = PointVelocityMps(PointM);
		SteerRad = 0;
		if (i == 0 || i == 1)
			SteerRad = V14WheelSteer(i,EffectiveSteerRad());
		LongDir = SteerLongDir(Fwd, Up, SteerRad);
		if (VSize(LongDir) < 0.05)
			LongDir = Fwd;
		VLong = V Dot LongDir;
		if (ModernTorqueDriveActive())
			WheelSpinRad[i] += WheelOmegaRadps[i] * DT;
		else
			WheelSpinRad[i] += VLong / RadiusM * DT;
		while (WheelSpinRad[i] > 6.283185)
			WheelSpinRad[i] = WheelSpinRad[i] - 6.283185;
		while (WheelSpinRad[i] < -6.283185)
			WheelSpinRad[i] = WheelSpinRad[i] + 6.283185;
	}
}

simulated function rotator WheelWorldRot(int i, vector Fwd, vector Right, vector Up)
{
	local float SteerRad, C, S, Cs, Ss;
	local vector LongDir, Axle, MeshX, MeshY, MeshZ;

	// Kingpin = body Up so steer/roll stay correct after chassis Pitch/Roll.
	// HB227BulldogWheel/WheelR: disc in XZ, axle = local Y (AABB 42?????????????26?????????????42).
	// Positive spin = forward roll: front of the tyre moves down (around +Y).
	// Physical attachments are not moved to fit the mesh.
	SteerRad = 0;
	if (i == 0 || i == 1)
		SteerRad = V14WheelSteer(i,EffectiveSteerRad());
	Cs = Cos(SteerRad);
	Ss = Sin(SteerRad);
	LongDir = Fwd * Cs + Right * Ss;
	Axle = Right * Cs - Fwd * Ss;
	C = Cos(WheelSpinRad[i]);
	S = Sin(WheelSpinRad[i]);
	MeshX = LongDir * C - Up * S;
	MeshY = Axle;
	if (VSize(MeshX) < 0.05 || VSize(MeshY) < 0.05)
		return Rotation;
	MeshX = Normal(MeshX);
	MeshY = Normal(MeshY);
	MeshZ = MeshX Cross MeshY;
	if (VSize(MeshZ) < 0.05)
		return Rotation;
	MeshZ = Normal(MeshZ);
	MeshY = Normal(MeshZ Cross MeshX);
	return OrthoRotation(MeshX, MeshY, MeshZ);
}

simulated function UpdateVisualWheels()
{
	local int i;
	local vector Fwd, Right, Up, Attach, Axis, Center;

	if (!bVisualWheelsEnabled)
		return;
	GetAxes(Rotation, Fwd, Right, Up);
	for (i = 0; i < WheelCount; ++i)
	{
		if (VisWheels[i] == None)
			continue;
		Attach = Location
			+ Fwd * SuspensionAttachmentUU[i].X
			+ Right * SuspensionAttachmentUU[i].Y
			+ Up * SuspensionAttachmentUU[i].Z;
		Axis = Fwd * SuspensionAxisBody[i].X
			+ Right * SuspensionAxisBody[i].Y
			+ Up * SuspensionAxisBody[i].Z;
		Center = Attach + Axis * VisualWheelLengthUUAt(i);
		VisWheels[i].SetLocation(Center);
		VisWheels[i].SetRotation(WheelWorldRot(i, Fwd, Right, Up));
		VisWheels[i].DrawScale3D.X = 1;
		VisWheels[i].DrawScale3D.Y = 1;
		VisWheels[i].DrawScale3D.Z = 1;
	}
}

simulated function UpdateChassisVisuals()
{
	local vector Fwd, Right, Up;
	GetAxes(Rotation, Fwd, Right, Up);
	if (Vis != None)
	{
		Vis.SetLocation(Location);
		Vis.SetRotation(Rotation);
	}
	if (VisNose != None)
	{
		VisNose.SetLocation(Location + Fwd * (ChassisHalfUU.X + 10) + Up * ChassisHalfUU.Z);
		VisNose.SetRotation(Rotation);
	}
	if (VisTail != None)
	{
		VisTail.SetLocation(Location - Fwd * (ChassisHalfUU.X + 10) + Up * ChassisHalfUU.Z);
		VisTail.SetRotation(Rotation);
	}
	UpdateVisualWheels();
}

simulated function PostBeginPlay()
{
	local float Hx, Hy, Hz;
	Super.PostBeginPlay();
 if(Role!=ROLE_Authority){SetPhysics(PHYS_None);SetCollision(False,False,False);bCollideWorld=False;return;}
 SetPhysics(PHYS_None);
	SetCollision(False, False, False);
	bCollideWorld = False;
	bBlockZeroExtentTraces = True;
	bBlockNonZeroExtentTraces = True;

	FixedDt = 1.0 / 60.0;
	MaxSubsteps = 8;
	AccumDt = 0;

	ApplyChassisProfileFromGame();
 if(HB2TestGame(Level.Game)!=None){bKWI=HB2TestGame(Level.Game).bKWI;bKWI3=HB2TestGame(Level.Game).bKWI3;bKWITime=HB2TestGame(Level.Game).bKWITime;}
 KWIFrameTime=-1;
 if(HB2TestGame(Level.Game)!=None){V157Mask=HB2TestGame(Level.Game).V157AssistMask;bV158Recorder=HB2TestGame(Level.Game).bV158Recorder;}
 if(bV158Recorder)Log("HB2_FR_ENABLED body="$Self$" hz=60 pre=60 post=60 maxEvents=12");
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV154RuntimeActive && (HB2TestGame(Level.Game).V154RuntimeMask&1)!=0 && !UsesSplitBulldog() && ChassisProfile=="p15_vehicle")V155ArchMode=HB2TestGame(Level.Game).V155ArchMode;
 if(V155ArchMode==5){if(WheelCount==6)V155ArchMode=4;else V155ArchMode=2;}
 if(V155ArchMode==11){if(WheelCount==6)V155ArchMode=6;else V155ArchMode=8;}
 if(V155ArchMode>0)Log("HB2_V155_ARCH body="$Self$" mode="$V155ArchMode$" front="$V155HardMinUU(0)$" rear="$V155HardMinUU(2));
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV154RuntimeActive){bV154Active=True;V154Mask=HB2TestGame(Level.Game).V154RuntimeMask;Log("HB2_V154_RUNTIME body="$Self$" active=True mask="$V154Mask);}
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV153RuntimeShadow){bV153WheelShadow=True;Log("HB2_V153_RUNTIME body="$Self$" shadow=True");}
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).V152RuntimeMode>0){V152WheelMode=HB2TestGame(Level.Game).V152RuntimeMode;Log("HB2_V152_RUNTIME body="$Self$" mode="$V152WheelMode);}
	EngineRPM = EngineIdleRPM;
	LastEngineSoundPitch = 64;
	SoundPitch = 64;
	bManualOccupancy=bStandaloneVehicle || (HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bManualMount);
 if (ModernVehicleProfileActive() && !bManualOccupancy)
		AmbientSound = Sound(DynamicLoadObject("ArmadilloSFX.Engine1",class'Sound',True));
	else
		AmbientSound = None;
	Log("HB2_AUDIO_INIT sound="$AmbientSound
		$" pitch="$SoundPitch$" idleRPM="$EngineIdleRPM
		$" maxRPM="$EngineRedlineRPM$" speedGovernorKmh="
		$MaxRoadSpeedMps * 3.6);

	Core = Spawn(class'HBVehicleBridge3D', Self);
	if (Core == None)
	{
		Warn("HB2 FAIL: HBVehicleBridge3D spawn failed");
		return;
	}
	Hx = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.X);
	Hy = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Y);
	Hz = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Z);
	if (!Core.NativeInit(MassKg, Hx, Hy, Hz))
	{
		Warn("HB2 FAIL: NativeInit failed");
		return;
	}
	// Gravity in SI; Unreal Z-up. Mirror the fixed native values so the
	// world-query prediction follows the same semi-implicit step.
	CoreGravityMps2 = vect(0,0,-9.81);
	CoreLinearDamping = 0.02;
	Core.NativeSetGravity(CoreGravityMps2.X, CoreGravityMps2.Y, CoreGravityMps2.Z);
	if (HB2TestGame(Level.Game) != None && HB2TestGame(Level.Game).bP0
		&& !HB2TestGame(Level.Game).bP1)
		bSuspensionEnabled = False;
	if (bSuspensionEnabled && !ConfigureSuspension())
	{
		Warn("HB2 FAIL: suspension configuration rejected");
		return;
	}
	if (!PushActorToCore(vect(0,0,0)))
	{
		Warn("HB2 FAIL: initial NativeSetRigidState rejected");
		return;
	}
	bReady = True;
	bLastStepOK = True;

	bLastActorSyncOK = True;
	LastSafeLoc = Location;
	NextLogTime = Level.TimeSeconds + 0.25;

	if (Level.NetMode != NM_DedicatedServer)
	{
		Vis = Spawn(class'HB2Vis',,, Location, Rotation);
		if (Vis != None)
			Vis.ApplyChassisVisual(ChassisHalfUU, ChassisProfile);
		VisNose = Spawn(class'HB2Vis',,, Location, Rotation);
		if (VisNose != None)
			VisNose.ApplyMarker(True);
		VisTail = Spawn(class'HB2Vis',,, Location, Rotation);
		if (VisTail != None)
			VisTail.ApplyMarker(False);
		ResolveVisualWheelsEnabled();
		if (bVisualWheelsEnabled)
			SpawnVisualWheels();
		UpdateChassisVisuals();
		Log("HB2: Vis="$Vis$" nose="$VisNose$" tail="$VisTail
			$" visualWheels="$bVisualWheelsEnabled);
		LogVisVersusPhysics();
 if(Level.NetMode!=NM_Standalone)NetMakeVisualLocal();
 }
 if(Level.NetMode!=NM_Standalone)DrawType=DT_None;
	Log("HB2_API ready version="$Core.OutAPIVersion$" profile="$ChassisProfile
		$" control="$ControlProfile$" mass="$MassKg$" halfUU="$ChassisHalfUU$" halfScalar="$HalfExtentUU
		$" Ikgm2="$BoxInertiaKgM2(0)$","$BoxInertiaKgM2(1)$","$BoxInertiaKgM2(2)
		$" clearanceUU="$GroundClearanceUU()$" spawnHeightUU="$ChassisSpawnHeightUU()
		$" tireMu="$TireMu$" maxSteerRad="$MaxSteerRad
		$" loc="$Location$" PHYS_None Core3D_authoritative noPhysX_calls suspension="$bSuspensionEnabled);
}

function bool ConfigureSuspension()
{
	local int i;
	local vector A;
	for (i = 0; i < WheelCount; ++i)
	{
		A = class'HB2WorldQuery'.static.UUToMVec(SuspensionAttachmentUU[i]);
		if (!Core.NativeConfigureSuspensionPoint(i,
			A.X, A.Y, A.Z,
			SuspensionAxisBody[i].X, SuspensionAxisBody[i].Y,
			SuspensionAxisBody[i].Z,
			class'HB2WorldQuery'.static.UUToM(SuspensionRestUU[i]),
			class'HB2WorldQuery'.static.UUToM(V155SoftMinUU(i)),
			class'HB2WorldQuery'.static.UUToM(SuspensionMaxUU[i]),
			SuspensionSpringNpm[i], SuspensionDamperCompressionNspm[i],
			SuspensionDamperReboundNspm[i], SuspensionBumpStopNpm[i],
			SuspensionMinNormalAlignment[i]))
			return False;
	}
	Log("HB2_P1 suspension configured points="$WheelCount);
	return True;
}

function BuildCoreQuatFromActorRotation(
	rotator ActorRot,
	out float Qw, out float Qx, out float Qy, out float Qz)
{
	local float Yaw, Pitch, Roll;
	local float CY, SY, CP, SP, CR, SR;
	Yaw = ActorRot.Yaw * (2.0 * 3.14159265 / 65536.0);
	// Unreal Pitch/Roll signs are opposite the solver's right-handed axes.
	Pitch = -ActorRot.Pitch * (2.0 * 3.14159265 / 65536.0);
	Roll = -ActorRot.Roll * (2.0 * 3.14159265 / 65536.0);
	CY = Cos(Yaw * 0.5); SY = Sin(Yaw * 0.5);
	CP = Cos(Pitch * 0.5); SP = Sin(Pitch * 0.5);
	CR = Cos(Roll * 0.5); SR = Sin(Roll * 0.5);
	Qw = CR*CP*CY + SR*SP*SY;
	Qx = SR*CP*CY - CR*SP*SY;
	Qy = CR*SP*CY + SR*CP*SY;
	Qz = CR*CP*SY - SR*SP*CY;
}

function bool PushActorToCore(vector VelUU)
{
	local vector Pm, Vm;
	local float Qw, Qx, Qy, Qz;
	Pm = class'HB2WorldQuery'.static.UUToMVec(Location);
	Vm = class'HB2WorldQuery'.static.UUToMVec(VelUU);
	BuildCoreQuatFromActorRotation(Rotation, Qw, Qx, Qy, Qz);
	return Core != None && Core.bReady && Core.NativeSetRigidState(
		Pm.X, Pm.Y, Pm.Z, Vm.X, Vm.Y, Vm.Z,
		Qw, Qx, Qy, Qz, 0, 0, 0);
}

function bool PullCoreToActor()
{
	local vector P, V;
	local rotator R;
	P.X = Core.OutPosX_m; P.Y = Core.OutPosY_m; P.Z = Core.OutPosZ_m;
	V.X = Core.OutVelX_mps; V.Y = Core.OutVelY_mps; V.Z = Core.OutVelZ_mps;
	P = class'HB2WorldQuery'.static.MToUUVec(P);
	V = class'HB2WorldQuery'.static.MToUUVec(V);
	R.Yaw = int(Core.OutYaw_rad * 10430.3783505); // rad ??????????????????? UU rotator (~65536/2pi)
	R.Pitch = int(-Core.OutPitch_rad * 10430.3783505);
	R.Roll = int(-Core.OutRoll_rad * 10430.3783505);
	if (!SetLocation(P, R))
	{
		ActorSyncFailureCount++;
		bLastActorSyncOK = False;
		Warn("HB2_SYNC FAIL count="$ActorSyncFailureCount$" target="$P$" rot="$R);
		return False;
	}
	Velocity = V; // telemetry only; PHYS_None
	bLastActorSyncOK = True;
	UpdateChassisVisuals();
	return True;
}

function V182Lifecycle(bool bStart)
{ /* Optional game audio omitted from public physics source. */ }
function SetMountEngine(bool bStart)
{
 if(!bManualOccupancy || Role!=ROLE_Authority || bArmorDestroyed)return;
 if(bStart)
 {
  if(MountEngineState==1 || MountEngineState==2)return;
  AmbientSound=None;
  MountEngineState=1;MountEngineUntil=Level.TimeSeconds+1.0;
  if(V182AudioEnabled() || V183Enabled())V182Lifecycle(True);
  
  Log("HB2_MOUNT engine STARTING "$Self);
 }
 else
 {
  if(MountEngineState==0 || MountEngineState==3)return;
  AmbientSound=None;
  V182StopMixer();MountEngineState=3;MountEngineUntil=Level.TimeSeconds+1.0;
  if(V182AudioEnabled() || V183Enabled())V182Lifecycle(False);
  
  Log("HB2_MOUNT engine STOPPING "$Self);
 }
}
function TickMountEngine()
{
 if(!bManualOccupancy || bArmorDestroyed)return;
 if(MountEngineState==1 && Level.TimeSeconds>=MountEngineUntil)
 {
  MountEngineState=2;AmbientSound=Sound(DynamicLoadObject("ArmadilloSFX.Engine1",class'Sound',True));
  Log("HB2_MOUNT engine RUNNING "$Self);
 }
 else if(MountEngineState==3 && Level.TimeSeconds>=MountEngineUntil)
 {
  MountEngineState=0;AmbientSound=None;
  Log("HB2_MOUNT engine PARKED "$Self);
 }
 if(MountEngineState!=2){LastGas=0;LastSteer=0;LastBrake=1;}
}
simulated function vector DriverSeatLocation()
{
 local vector X,Y,Z;
 GetAxes(Rotation,X,Y,Z);
 return Location + X*DriverSeatOffsetUU.X + Y*DriverSeatOffsetUU.Y + Z*DriverSeatOffsetUU.Z;
}
function SyncDriverSeat()
{
 if(CrushDriver!=None && CrushDriver.bEntered && CrushDriver.Body==Self)
  CrushDriver.SetLocation(DriverSeatLocation());
 if(ExternalSeat!=None && ExternalSeat.Driver!=None)
  ExternalSeat.Driver.SetLocation(DriverSeatLocation());
}
function SetCrushDriver(HB2Driver D)
{
 if(Role!=ROLE_Authority)return;
 if(Level.NetMode!=NM_Standalone && CrushDriver!=None && D==None){LastGas=0;LastSteer=0;LastBrake=1;bDriverActive=False;}
	if(D!=None)SetMountEngine(True);
 if(D==None && CrushDriver!=None)SetMountEngine(False);
 CrushDriver = D;
	if (D != None)
		Instigator = D;
	else
		Instigator = None;
}

function Pawn CrushInstigator()
{
	if (CrushDriver != None)
		return CrushDriver;
	return Instigator;
}

function bool CrushCooldownActive(Actor Victim)
{
	local int i;
	if (Victim == None)
		return False;
	for (i = 0; i < 8; ++i)
	{
		if (CrushCooldownPawn[i] == Victim && Level.TimeSeconds < CrushCooldownUntil[i])
			return True;
	}
	return False;
}

function ArmCrushCooldown(Actor Victim)
{
	local int i, Free;
	if (Victim == None)
		return;
	Free = -1;
	for (i = 0; i < 8; ++i)
	{
		if (CrushCooldownPawn[i] == Victim)
		{
			CrushCooldownUntil[i] = Level.TimeSeconds + CrushCooldownSec;
			return;
		}
		if (Free < 0 && (CrushCooldownPawn[i] == None
			|| Level.TimeSeconds >= CrushCooldownUntil[i]))
			Free = i;
	}
	if (Free < 0)
		Free = 0;
	CrushCooldownPawn[Free] = Victim;
	CrushCooldownUntil[Free] = Level.TimeSeconds + CrushCooldownSec;
}

// Distance from a pawn's XY center to the yaw-oriented chassis rectangle.
function float PawnPlanarGapSq(vector Offset)
{
	local float X, Y;
	X = FMax(0.0, Abs(Offset.X) - ChassisHalfUU.X);
	Y = FMax(0.0, Abs(Offset.Y) - ChassisHalfUU.Y);
	return X*X + Y*Y;
}

// Sweep a yaw-oriented rectangle against the pawn cylinder, with vertical
// bounds from the full rotated chassis. Return the first contact in the step.
function bool SweepPawnCylinder(vector StartUU, vector DeltaUU, Pawn P,
	out float Time, out vector NormalUU, out float DepthUU)
{
	local vector S, D, AtHit, Nearest, Bounds;
	local rotator YawOnly;
	local float Lo, Hi, A, B, Z, R2, Middle, First, Last;
	local int i;

	Bounds = ChassisAABBProxyUU();
	YawOnly.Yaw = Rotation.Yaw;
	S = (StartUU - P.Location) << YawOnly;
	D = DeltaUU << YawOnly;
	Z = Bounds.Z + P.CollisionHeight;
	Lo = 0.0;
	Hi = 1.0;
	if (Abs(D.Z) < 0.0001)
	{
		if (Abs(S.Z) >= Z)
			return False;
	}
	else
	{
		A = (-Z - S.Z) / D.Z;
		B = (Z - S.Z) / D.Z;
		Lo = FMax(Lo, FMin(A, B));
		Hi = FMin(Hi, FMax(A, B));
		if (Lo > Hi)
			return False;
	}

	// Reject cheap axis bounds before searching the rounded corners.
	if (FMin(S.X, S.X + D.X) > ChassisHalfUU.X + P.CollisionRadius
		|| FMax(S.X, S.X + D.X) < -ChassisHalfUU.X - P.CollisionRadius
		|| FMin(S.Y, S.Y + D.Y) > ChassisHalfUU.Y + P.CollisionRadius
		|| FMax(S.Y, S.Y + D.Y) < -ChassisHalfUU.Y - P.CollisionRadius)
		return False;
	R2 = P.CollisionRadius * P.CollisionRadius;
	Time = Lo;
	if (PawnPlanarGapSq(S + D * Lo) > R2)
	{
		// Distance squared along the segment is convex. Find its minimum
		// inside the vertical interval, then bisect the entry side.
		First = Lo;
		Last = Hi;
		for (i = 0; i < 14; ++i)
		{
			A = (2.0 * First + Last) / 3.0;
			B = (First + 2.0 * Last) / 3.0;
			if (PawnPlanarGapSq(S + D * A) <= PawnPlanarGapSq(S + D * B))
				Last = B;
			else
				First = A;
		}
		Hi = FClamp((First + Last) * 0.5, Lo, Hi);
		if (PawnPlanarGapSq(S + D * Hi) > R2)
			return False;
		for (i = 0; i < 12; ++i)
		{
			Middle = (Lo + Hi) * 0.5;
			if (PawnPlanarGapSq(S + D * Middle) > R2)
				Lo = Middle;
			else
				Hi = Middle;
		}
		Time = Hi;
	}

	AtHit = S + D * Time;
	Nearest.X = AtHit.X - FClamp(AtHit.X, -ChassisHalfUU.X, ChassisHalfUU.X);
	Nearest.Y = AtHit.Y - FClamp(AtHit.Y, -ChassisHalfUU.Y, ChassisHalfUU.Y);
	DepthUU = 0.0;
	if (Abs(Abs(AtHit.Z) - Z) < 0.05 && Abs(D.Z) > 0.0001
		&& Abs(S.Z) >= Z)
	{
		NormalUU = vect(0,0,1);
		if (AtHit.Z < 0)
			NormalUU = -NormalUU;
	}
	else if (VSize(Nearest) > 0.001)
	{
		NormalUU = Normal(Nearest) >> YawOnly;
		if (Time <= 0.0001)
			DepthUU = FMax(0.0, P.CollisionRadius - VSize(Nearest));
	}
	else
	{
		A = ChassisHalfUU.X - Abs(AtHit.X);
		B = ChassisHalfUU.Y - Abs(AtHit.Y);
		if (A < B)
		{
			Nearest = vect(1,0,0);
			if (AtHit.X < 0)
				Nearest = -Nearest;
		}
		else
		{
			Nearest = vect(0,1,0);
			if (AtHit.Y < 0)
				Nearest = -Nearest;
		}
		NormalUU = Nearest >> YawOnly;
		DepthUU = P.CollisionRadius + FMin(A, B);
	}
	return True;
}

function bool CanCollideWithPawn(Pawn SP)
{
 if(SP==None || SP.bDeleteMe || SP.Health<=0 || !SP.bCollideActors || SP==CrushDriver || SP==Instigator)return False;
 if(ExternalSeat!=None && SP==ExternalSeat.Driver)return False;
 if(HB2Driver(SP)!=None && HB2Driver(SP).bEntered)return False;
 return True;
}
function bool ShouldSolvePawnContact(Pawn SP)
{
 return bPawnSolverContactsEnabled && CanCollideWithPawn(SP) && SP.Mass>=PawnSolverMinMass;
}
function EnsurePawnCollisionManager(float DT)
{
 if(Role!=ROLE_Authority || !ModernVehicleProfileActive() || bArmorDestroyed)return;
 if(!(bPawnBlockingEnabled || bPawnSolverContactsEnabled || bWheelPawnContactEnabled || bUnderbodyCrushEnabled || bCarcassCrushEnabled)){if(PawnCollisionManager!=None){PawnCollisionManager.Destroy();PawnCollisionManager=None;}return;}
 if(PawnCollisionManager==None)
 {
  PawnCollisionManager=Spawn(class'HB2PawnCollisionManager',Self);
  if(PawnCollisionManager!=None)PawnCollisionManager.Body=Self;
 }
 if(PawnCollisionManager!=None)PawnCollisionManager.RefreshCandidates(DT);
}

function GatherPawnContact(vector StartUU, vector PredVelM)
{
	local Pawn SP;
	local vector DeltaUU, Center, N, Point, RayEnd, HitLoc, HitNorm, Bounds;
	local float RadiusUU, T, DepthUU, SupportUU, ClosingMps;
 local int PawnIndex;

	PawnContact = None;
	PawnContactTime = 2.0;
	if (!bPawnSolverContactsEnabled || !ModernVehicleProfileActive() || PawnCollisionManager==None || bArmorDestroyed)
		return;

	DeltaUU = class'HB2WorldQuery'.static.MToUUVec(PredVelM * FixedDt);
	Bounds = ChassisAABBProxyUU();
	Center = StartUU + DeltaUU * 0.5;
	// RadiusActors tests actor origins, so use PawnList and size-aware
	// bounds to handle large creatures as well as small ones.
	for(PawnIndex=0;PawnIndex<PawnCollisionManager.Candidates.Size();PawnIndex++)
	{
 SP=PawnCollisionManager.Candidates[PawnIndex];
 if (!ShouldSolvePawnContact(SP))
			continue;
		RadiusUU = VSize(Bounds) + VSize(DeltaUU) * 0.5
			+ FMax(SP.CollisionHeight, SP.CollisionRadius) + CrushSearchPaddingUU;
		if (VSize(SP.Location - Center) > RadiusUU
			|| !SweepPawnCylinder(StartUU, DeltaUU, SP, T, N, DepthUU)
			|| T >= PawnContactTime)
			continue;
		ClosingMps = -((PredVelM - ContactSurfaceVelocityMps(SP)) Dot N);
		if (DepthUU <= 0.01 && ClosingMps <= 0.0 && (DeltaUU Dot N) >= 0.0)
			continue;

		Point = StartUU + DeltaUU * T;
		SupportUU = class'HB2WorldQuery'.static.OBBSupportRadius(ChassisHalfUU, Rotation, N);
		RayEnd = Point - N * FMax(0.0, SupportUU - FMin(DepthUU, SupportUU));
		if (class'HB2WorldQuery'.static.V15Trace(Self,HitLoc, HitNorm, RayEnd, Point, True, vect(0,0,0),
			class'HB2WorldQuery'.static.VehicleTraceFlags(True),4) != None)
			continue;
		PawnContact = SP;
		PawnContactTime = T;
		PawnContactNormal = N;
		PawnContactClosingMps = FMax(0.0, ClosingMps);
		PawnContactDepthUU = DepthUU;
		PawnContactCenterUU = Point;
		PawnContactPointUU = RayEnd;
	}

	if (PawnContact != None && ContactCount < 16)
		AddPointContact(PawnContactPointUU, PawnContactNormal,
			FMin(PawnContactDepthUU, 6.0), 0.0, PawnContact, 1201);
}

// Core3D integrates position before solving contacts. Keep its resolved
// tangent velocity and rotation, and remove residual travel through the pawn.
function bool ConstrainPawnContact()
{
	local vector P, V, N;
	local float IntoUU, IntoMps;
	if (PawnContact == None)
		return True;
	N = PawnContactNormal;
	P.X = Core.OutPosX_m;
	P.Y = Core.OutPosY_m;
	P.Z = Core.OutPosZ_m;
	P = class'HB2WorldQuery'.static.MToUUVec(P);
	IntoUU = -((P - PawnContactCenterUU) Dot N);
	V.X = Core.OutVelX_mps;
	V.Y = Core.OutVelY_mps;
	V.Z = Core.OutVelZ_mps;
	IntoMps = -((V - ContactSurfaceVelocityMps(PawnContact)) Dot N);
	if (IntoUU <= 0.0 && IntoMps <= 0.0 && PawnContactDepthUU <= 0.01)
		return True;
	P += N * (FMax(0.0, IntoUU + FMin(PawnContactDepthUU, 6.0)));
	P = class'HB2WorldQuery'.static.UUToMVec(P);
	V += N * FMax(0.0, IntoMps);
	return Core.NativeSetRigidState(P.X, P.Y, P.Z, V.X, V.Y, V.Z,
		Core.OutQuatW, Core.OutQuatX, Core.OutQuatY, Core.OutQuatZ,
		Core.OutAngX_radps, Core.OutAngY_radps, Core.OutAngZ_radps);
}

function DamagePawnContact(Pawn P,int DamageI,vector Hit,vector Momentum,string Source)
{
 if(Role!=ROLE_Authority || !bPawnCrushEnabled || !CanCollideWithPawn(P) || DamageI<=0 || CrushCooldownActive(P))return;
 ArmCrushCooldown(P);
 P.TakeDamage(DamageI,CrushInstigator(),Hit,Momentum,'Crushed');
 LastCrushDamage=DamageI;
 Log("HB2_PAWN_DAMAGE source="$Source$" pawn="$P.Class$" dmg="$DamageI$" hp="$P.Health);
}
function DamagePawnImpact(Pawn P,float ClosingMps,vector Hit,vector N)
{
 local float Span,DamageF;
 local int DamageI;
 if(ClosingMps<CrushEnterMps || CrushCooldownActive(P))return;
 Span=FMax(0.05,CrushRefMps-CrushEnterMps);
 DamageF=CrushDamageAtRef*(ClosingMps-CrushEnterMps)/Span;
 DamageI=int(FClamp(DamageF,0,CrushDamageAtRef*CrushDamageMaxMult)+0.5);
 LastCrushClosingMps=ClosingMps;
 DamagePawnContact(P,DamageI,Hit,-N*(MassKg*ClosingMps*0.35),"impact");
}
function ApplyPawnCrush()
{
 if(Role!=ROLE_Authority || !CanCollideWithPawn(PawnContact))return;
 DamagePawnImpact(PawnContact,PawnContactClosingMps,PawnContactPointUU,PawnContactNormal);
}

function string ClassifyHit(Actor Hit)
{
	if (Hit == None)
		return "None";
	if (Hit == Level)
		return "BSP";
	if (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh)
		return "StaticMesh";
	if (Hit.IsA('Mover'))
		return "Mover";
	if (Hit.IsA('HB2CollideMesh'))
		return "CollideMesh";
	if (Hit.Mesh != None && Hit.bCollideActors)
		return "ActorMesh";
	return "Actor";
}

function bool IsFiniteValue(float F)
{
	return F == F && Abs(F) < 1.0e30;
}

function bool IsCoreStateFinite()
{
	local float QNormSq;
	if (Core == None)
		return False;
	QNormSq = Core.OutQuatW*Core.OutQuatW + Core.OutQuatX*Core.OutQuatX
		+ Core.OutQuatY*Core.OutQuatY + Core.OutQuatZ*Core.OutQuatZ;
	return IsFiniteValue(Core.OutPosX_m) && IsFiniteValue(Core.OutPosY_m)
		&& IsFiniteValue(Core.OutPosZ_m) && IsFiniteValue(Core.OutVelX_mps)
		&& IsFiniteValue(Core.OutVelY_mps) && IsFiniteValue(Core.OutVelZ_mps)
		&& IsFiniteValue(Core.OutAngX_radps) && IsFiniteValue(Core.OutAngY_radps)
		&& IsFiniteValue(Core.OutAngZ_radps) && IsFiniteValue(QNormSq)
		&& QNormSq > 0.98 && QNormSq < 1.02;
}

function int ContactFeatureId(Actor Hit, bool bGround)
{
	local int Kind;
	if (Hit == Level) Kind = 1;
	else if (Hit != None && (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh)) Kind = 2;
	else if (Hit != None && Hit.IsA('Mover')) Kind = 3;
	else Kind = 4;
	// UE227 Trace does not expose a BSP node/triangle feature identifier to
	// script. Query slot + kind + corner index (x10) identifies face-manifold
	// points so Core3D will not merge them.
	if (bGround)
		return 100 + Kind;
	return 200 + Kind;
}

function int KWIFind(Mover M)
{
 local int I;
 for(I=0;I<KWITracks.Size();I++)
  if(KWITracks[I].Surface==M)return I;
 return -1;
}
function KWISample()
{
 local Mover M;
 local int I;
 local float T;
 local vector Lo,Hi;
 if(!bKWI)return;
 T=Level.TimeSeconds;
 if(KWIFrameTime==T && KWITracks.Size()>0)return;
 KWIFrameTime=T;bKWICandidate=False;
 foreach AllActors(class'Mover',M)
 {
  I=KWIFind(M);
  if(I<0)
  {
   I=KWITracks.Size();KWITracks.SetSize(I+1);
   KWITracks[I].Surface=M;KWITracks[I].Stamp=T;
  }
  KWITracks[I].Dt=T-KWITracks[I].Stamp;
  KWITracks[I].PrevPos=KWITracks[I].Pos;
  KWITracks[I].PrevX=KWITracks[I].X;KWITracks[I].PrevY=KWITracks[I].Y;KWITracks[I].PrevZ=KWITracks[I].Z;
  KWITracks[I].Pos=M.Location;
  GetAxes(M.Rotation,KWITracks[I].X,KWITracks[I].Y,KWITracks[I].Z);
  KWITracks[I].Stamp=T;
  if(M.bCollideActors && M.bBlockActors && Core!=None)
  {
   Lo=Core.V141MoverBounds(M,False);Hi=Core.V141MoverBounds(M,True);
   if(Location.X>=Lo.X-512 && Location.X<=Hi.X+512 && Location.Y>=Lo.Y-512 && Location.Y<=Hi.Y+512 && Location.Z>=Lo.Z-512 && Location.Z<=Hi.Z+512)bKWICandidate=True;
  }
 }
}
function vector KWIDisplacement(int I,vector P)
{
 local vector R,Prev;
 R=P-KWITracks[I].Pos;
 Prev=KWITracks[I].PrevPos+KWITracks[I].PrevX*(R Dot KWITracks[I].X)
  +KWITracks[I].PrevY*(R Dot KWITracks[I].Y)+KWITracks[I].PrevZ*(R Dot KWITracks[I].Z);
 return P-Prev;
}
function vector ContactSurfaceVelocityMps(Actor Hit,optional vector PointUU)
{
 local int I;
 if(Hit==None || Hit==Level)return vect(0,0,0);
 if(bKWI && Mover(Hit)!=None)
 {
  I=KWIFind(Mover(Hit));
  if(I>=0 && KWITracks[I].Dt>0.0001 && KWITracks[I].Dt<=0.25)
   return KWIDisplacement(I,PointUU)/(52.5*KWITracks[I].Dt);
 }
 return class'HB2WorldQuery'.static.UUToMVec(Hit.Velocity);
}
// Align a translational mover plane sampled at engine-frame end to
// the beginning of the fixed solver step. No changes to the actor.
function vector KWIWheelPlane(Actor Hit,vector P)
{
 local int I;
 if(!bKWITime || !V171Enabled() || Mover(Hit)==None)return P;
 I=KWIFind(Mover(Hit));
 if(I<0 || KWITracks[I].Dt<0.0001 || KWITracks[I].Dt>0.1)return P;
 if((KWITracks[I].X Dot KWITracks[I].PrevX)<0.99999 || (KWITracks[I].Y Dot KWITracks[I].PrevY)<0.99999 || (KWITracks[I].Z Dot KWITracks[I].PrevZ)<0.99999)return P;
 return P-(KWITracks[I].Pos-KWITracks[I].PrevPos)*FMin(KWIPlaneAge,KWITracks[I].Dt)/KWITracks[I].Dt;
}
function float KWITravelAllowance(Actor Hit, vector PointUU, vector Axis)
{
 local int I;
 if(!bKWI || Mover(Hit)==None)return 0;
 I=KWIFind(Mover(Hit));
 if(I<0 || KWITracks[I].Dt<=0.0001 || KWITracks[I].Dt>0.25)return 0;
 return Abs(KWIDisplacement(I,PointUU) Dot Axis);
}
function KWIReport()
{
 local int I,J,N;
 local vector V;
 if(!bKWI || Level.TimeSeconds<KWINextLog)return;
 KWINextLog=Level.TimeSeconds+0.25;
 for(I=0;I<KWITracks.Size();I++)
 {
  if(KWITracks[I].Surface==None || VSize(KWITracks[I].Pos-Location)>6000)continue;
  N=0;for(J=0;J<WheelCount;J++)if(LastWheelHitActor[J]==KWITracks[I].Surface && PrevWheelHadContact[J]==1)N++;
  V=ContactSurfaceVelocityMps(KWITracks[I].Surface,Location)*52.5;
  Log("HB2_KWI body="$Self$" mover="$KWITracks[I].Surface$" loc="$KWITracks[I].Pos$" dt="$KWITracks[I].Dt$" measuredUU="$V$" engineUU="$KWITracks[I].Surface.Velocity$" wheelSupports="$N$" penUU="$LastMaxPenUU);
 }
}

function AddPointContact(
	vector PointUU,
	vector HitNorm,
	float PenUU,
	float ContactRestitution,
	Actor Hit,
	int FeatureId,
	optional float FrictionScale)
{
	local vector PointM, SurfaceVelM;
	if (FrictionScale<=0.0) FrictionScale=1.0;
	PointM = class'HB2WorldQuery'.static.UUToMVec(PointUU);
	SurfaceVelM = ContactSurfaceVelocityMps(Hit,PointUU);
	Core.NativeAddContactAtPoint(
		PointM.X, PointM.Y, PointM.Z,
		HitNorm.X, HitNorm.Y, HitNorm.Z,
		class'HB2WorldQuery'.static.UUToM(PenUU),
		ContactRestitution, Friction * FrictionScale,
		SurfaceVelM.X, SurfaceVelM.Y, SurfaceVelM.Z,
		FeatureId);
	ContactCount++;
	if(bV158Sample)V158Contact(PointUU,HitNorm,PenUU,Hit,FeatureId,Friction*FrictionScale);
 LastContactPointUU = PointUU;
	LastApplyPointUU = PointUU;
	LastContactNormal = HitNorm;
	LastHitActor = Hit;
	LastHitKind = ClassifyHit(Hit);
	if (PenUU > LastMaxPenUU)
		LastMaxPenUU = PenUU;
}

// 1-4 contacts on a verified world plane. Corners in front of the plane are
// skipped so a vertex/edge stays a vertex/edge. Distinct feature IDs keep
// Core3D from merging them into one impulse.
 // V11.1: local slice of the chassis OBB at the actual reaction point.
function float V111LocalDepth(vector Center,vector Point,vector N)
{
 local vector P,D;
 local float NearT,FarT;
 P=(Point-Center) << Rotation;
 D=Normal(N) << Rotation;
 if(VSize(D)<0.5)return 0;
 NearT=-100000;FarT=100000;
 if(!V9ClipPlane(P,D,vect(1,0,0),ChassisHalfUU.X,NearT,FarT))return 0;
 if(!V9ClipPlane(P,D,vect(-1,0,0),ChassisHalfUU.X,NearT,FarT))return 0;
 if(!V9ClipPlane(P,D,vect(0,1,0),ChassisHalfUU.Y,NearT,FarT))return 0;
 if(!V9ClipPlane(P,D,vect(0,-1,0),ChassisHalfUU.Y,NearT,FarT))return 0;
 if(!V9ClipPlane(P,D,vect(0,0,1),ChassisHalfUU.Z,NearT,FarT))return 0;
 if(!V9ClipPlane(P,D,vect(0,0,-1),ChassisHalfUU.Z,NearT,FarT))return 0;
 if(FarT<0 || NearT>=0)return 0;
 return -NearT;
}
function float V111PlaneDepth(vector Center,vector Point,vector N,float OldDepth)
{
 local float Depth;
 Depth=V111LocalDepth(Center,Point,N);
 V111DepthChecks++;
 V111MaxDepthDelta=FMax(V111MaxDepthDelta,OldDepth-Depth);
 if(Depth<=0.01)V111DepthRejects++;
 else if(Depth<OldDepth-0.01)V111DepthReduced++;
 if(bDiagnosticLog && OldDepth-Depth>12 && V111DepthChecks<=32)
  Log("HB2_V111_DEPTH old="$OldDepth$" local="$Depth$" p="$Point$" n="$N);
 return FMin(OldDepth,Depth);
}
function bool V121VerifySample(vector Center,vector Plane,vector Normal0,out vector Point,out float Depth)
{
 local vector N,H,HN,LocalH;
 local Actor Hit;
 local float Dist,NewDepth;
 bV121LastVerified=False;
 if(Depth<26.25)return True;
 N=Normal(Normal0);V121Checks++;
 if(!class'HB2WorldQuery'.static.GroundQuery(Self,Point+N*8,-N,16,False,H,HN,Dist,Hit)
  || Hit!=Level || (Normal(HN) Dot N)<0.98 || VSize(H-Point)>3
  || Abs((H-Plane) Dot N)>2)
 {V121Rejects++;return False;}
 LocalH=(H-Center)<<Rotation;
 // Tolerance covers Unreal rotation quantisation at a corner only.
 NewDepth=Core.NativeV12Depth(LocalH,N<<Rotation,ChassisHalfUU+vect(0.1,0.1,0.1),Depth);
 if(NewDepth<0){V121Ambiguous++;return True;}
 bV121LastVerified=True;
 if(NewDepth<Depth-0.25){V121Reduced++;Depth=NewDepth;Point=H;}
 return True;
}
function int V122Feature(int Id, float Depth, bool bVerified)
{
 if(bV122Recovery && bVerified && Depth>=10.5)
 {V122DeepContacts++;return Id+1073741824;}
 return Id;
}
function int AddVerifiedPlaneContacts(
	vector ProposedUU,
	vector SurfaceUU,
	vector HitNorm,
	float ContactRestitution,
	Actor Hit,
	bool bGround)
{
	local vector Extent, C0, C1, C2, C3, Corner, Apply, LocalSurface;
	local float PenUU, Sep, MaxRxN, BestSep, SecondSep;
	local int i, Added, BaseId, BestI, SecondI;
 local bool bNativeBSP,bSampleOK;

	HitNorm = Normal(HitNorm);
	Extent = ChassisHalfUU;
 bNativeBSP=bV121FiniteManifold && bSuspensionEnabled && Hit==Level;
	class'HB2WorldQuery'.static.OBBFaceCorners(
		ProposedUU, Extent, Rotation, HitNorm, C0, C1, C2, C3);
	BaseId = ContactFeatureId(Hit, bGround);
	Added = 0;
	MaxRxN = 0;
	BestSep = 100000;
	SecondSep = 100000;
	BestI = -1;
	SecondI = -1;
	LastSurfacePointUU = SurfaceUU;
	LastContactNormal = HitNorm;
	for (i = 0; i < 4; ++i)
	{
		if (i == 0) Corner = C0;
		else if (i == 1) Corner = C1;
		else if (i == 2) Corner = C2;
		else Corner = C3;
		Sep = (Corner - SurfaceUU) Dot HitNorm;
		if (Sep < BestSep)
		{
			SecondSep = BestSep;
			SecondI = BestI;
			BestSep = Sep;
			BestI = i;
		}
		else if (Sep < SecondSep)
		{
			SecondSep = Sep;
			SecondI = i;
		}
		if (Sep > 12.0 || (bSuspensionEnabled && Sep > 0.5))
			continue;
		PenUU = FMax(0.0, -Sep);
		Apply = class'HB2WorldQuery'.static.ProjectOnPlane(Corner, SurfaceUU, HitNorm);
		if (bSuspensionEnabled
			&& !class'HB2WorldQuery'.static.VerifyBSPContactFootprint(
				Self, Hit, Apply, SurfaceUU, HitNorm, bVerifyMeshFootprints))
		{
			ChassisFootprintRejectCount++;
			continue;
		}
		MaxRxN = FMax(MaxRxN, VSize((Apply - ProposedUU) Cross HitNorm));
		if(bNativeBSP && !V121VerifySample(ProposedUU,SurfaceUU,HitNorm,Apply,PenUU))continue;
		AddPointContact(Apply, HitNorm, PenUU, ContactRestitution, Hit, V122Feature(BaseId + i * 10,PenUU,bNativeBSP && bV121LastVerified));
		if (Added == 0)
		{
			LastApplyPointUU = Apply;
			LastContactRUU = Apply - ProposedUU;
		}
		Added++;
	}
	// Swept AABB can report one vertex while the neighboring face-edge
	// corner is still on the same plane (Sep just outside 12 UU). Promote
	// that second corner so first contact is an edge, not a false vertex.
	if (Added == 1 && SecondI >= 0 && SecondSep <= FaceNeighborSepUU
		&& (!bSuspensionEnabled || SecondSep <= 0.5))
	{
		if (SecondI == 0) Corner = C0;
		else if (SecondI == 1) Corner = C1;
		else if (SecondI == 2) Corner = C2;
		else Corner = C3;
		PenUU = FMax(0.0, -SecondSep);
		Apply = class'HB2WorldQuery'.static.ProjectOnPlane(Corner, SurfaceUU, HitNorm);
		if (!bSuspensionEnabled
			|| class'HB2WorldQuery'.static.VerifyBSPContactFootprint(
				Self, Hit, Apply, SurfaceUU, HitNorm, bVerifyMeshFootprints))
		{
			MaxRxN = FMax(MaxRxN, VSize((Apply - ProposedUU) Cross HitNorm));
			bSampleOK=True;
			if(bNativeBSP)bSampleOK=V121VerifySample(ProposedUU,SurfaceUU,HitNorm,Apply,PenUU);
			if(bSampleOK)AddPointContact(Apply, HitNorm, PenUU, ContactRestitution, Hit, V122Feature(BaseId + SecondI * 10,PenUU,bNativeBSP && bV121LastVerified));
			if(bSampleOK)Added++;
		}
		else
			ChassisFootprintRejectCount++;
	}
	if (Added == 0)
	{
		if (bSuspensionEnabled)
		{
			// A narrow BSP patch may intersect the face without touching
			// corners. Use the real hit only if the OBB contains that point.
			LocalSurface = (SurfaceUU - ProposedUU) << Rotation;
			if (Abs(LocalSurface.X) > ChassisHalfUU.X + 1.0
				|| Abs(LocalSurface.Y) > ChassisHalfUU.Y + 1.0
				|| Abs(LocalSurface.Z) > ChassisHalfUU.Z + 1.0
				|| !class'HB2WorldQuery'.static.VerifyBSPContactFootprint(
					Self, Hit, SurfaceUU, SurfaceUU, HitNorm, bVerifyMeshFootprints))
			{
				ChassisFootprintRejectCount++;
				return 0;
			}
			Apply = SurfaceUU;
		}
		else
			Apply = class'HB2WorldQuery'.static.ProjectOnPlane(ProposedUU, SurfaceUU, HitNorm);
		PenUU = FMax(0.0, class'HB2WorldQuery'.static.OBBSupportRadius(Extent, Rotation, HitNorm)
			- ((ProposedUU - SurfaceUU) Dot HitNorm));
		if(bV111LocalBSPDepth && bSuspensionEnabled && Hit==Level)
        { PenUU=V111PlaneDepth(ProposedUU,Apply,HitNorm,PenUU); if(PenUU<=0.01)return 0; }
        LastContactRUU = Apply - ProposedUU;
		LastRxNLenUU = VSize(LastContactRUU Cross HitNorm);
		LastChassisContactMode = "plane_com";
		LastManifoldAdded = 1;
		LastFeatureBase = BaseId;
		if(bNativeBSP && !V121VerifySample(ProposedUU,SurfaceUU,HitNorm,Apply,PenUU))return 0;
 AddPointContact(Apply, HitNorm, PenUU, ContactRestitution, Hit, V122Feature(BaseId,PenUU,bNativeBSP && bV121LastVerified));
		return 1;
	}
	LastRxNLenUU = MaxRxN;
	LastChassisContactMode = "face_"$Added;
	LastManifoldAdded = Added;
	LastFeatureBase = BaseId;
	return Added;
}

function string CornerSepList(vector CenterUU, vector SurfaceUU, vector HitNorm)
{
	local vector Extent, C0, C1, C2, C3, Corner;
	local int i;
	local string S;
	HitNorm = Normal(HitNorm);
	Extent = ChassisHalfUU;
	class'HB2WorldQuery'.static.OBBFaceCorners(
		CenterUU, Extent, Rotation, HitNorm, C0, C1, C2, C3);
	S = "";
	for (i = 0; i < 4; ++i)
	{
		if (i == 0) Corner = C0;
		else if (i == 1) Corner = C1;
		else if (i == 2) Corner = C2;
		else Corner = C3;
		if (i > 0)
			S = S$",";
		S = S$((Corner - SurfaceUU) Dot HitNorm);
	}
	return S;
}

function float WheelSpringNAt(int i)
{
	if (i == 0) return Core.OutWheel0Spring_N;
	if (i == 1) return Core.OutWheel1Spring_N;
	if (i == 2) return Core.OutWheel2Spring_N;
	if (i == 3) return Core.OutWheel3Spring_N;
 if (i == 4) return Core.OutWheel4Spring_N;
 return Core.OutWheel5Spring_N;
}

function float WheelDamperNAt(int i)
{
	if (i == 0) return Core.OutWheel0Damper_N;
	if (i == 1) return Core.OutWheel1Damper_N;
	if (i == 2) return Core.OutWheel2Damper_N;
	if (i == 3) return Core.OutWheel3Damper_N;
 if (i == 4) return Core.OutWheel4Damper_N;
 return Core.OutWheel5Damper_N;
}

function bool AcceptWheelProbe(
	int i, vector AttachUU, vector AxisDown, vector HitLoc, vector HitNorm,
	float RadiusUU, out float LengthUU, out float LatUU)
{
	local vector N, Center, OnAxis;
	local float Align;

	LengthUU = 0;
	LatUU = 0;
	if (VSize(HitNorm) < 0.5)
		return False;
	N = Normal(HitNorm);
	Align = N Dot (AxisDown * -1.0);
	if (Align < SuspensionMinNormalAlignment[i])
		return False;
	Center = HitLoc + N * RadiusUU;
	LengthUU = (Center - AttachUU) Dot AxisDown;
	OnAxis = AttachUU + AxisDown * LengthUU;
	LatUU = VSize(Center - OnAxis);
	if (LatUU > RadiusUU * 0.70)
		return False;
	if (LengthUU < -2.0 || LengthUU > SuspensionMaxUU[i] + 0.5)
		return False;
	if (LengthUU < 0)
		LengthUU = 0;
	return True;
}

// Disc probes, not a sphere sweep. 227k Extent Trace is AABB. One contact
// is chosen: prefer the longer cluster when probes straddle a BSP edge;
// if compression exceeds |v_attach?????????D|?????????dt+10 UU and the previous plane is
// gone, that substep is an honest miss (no sticky contact, no bump slam).
function RefineWheelSupport(
	int I, vector AttachUU, vector AxisDown, float RadiusUU, Actor SurfaceActor,
	out vector SurfaceP, out vector SurfaceN, out float LengthUU)
{
	local float Align, TangentLength, Dist;
	local vector ActualPoint, ActualNormal, Tangent;
	local Actor ActualActor;

	Align = -(AxisDown Dot SurfaceN);
	if (Align < 0.35)
		return;
	TangentLength = (((AttachUU - SurfaceP) Dot SurfaceN) - RadiusUU) / Align;
	if (TangentLength < 0.0 || TangentLength > SuspensionMaxUU[I])
		return;
	if (Abs(TangentLength - LengthUU) < 0.05
		|| Abs(TangentLength - LengthUU) > RadiusUU * 0.30)
		return;
	Tangent = AttachUU + AxisDown*TangentLength - SurfaceN*RadiusUU;
	if (VSize(Tangent-SurfaceP) > RadiusUU * 0.70)
		return;
	// An offset ray may see a neighbouring face. Accept the tangent plane
	// only if the actual tangent point is on the same surface.
	if (!class'HB2WorldQuery'.static.GroundQuery(Self,
		Tangent+SurfaceN*4.0,-SurfaceN,8.0,True,ActualPoint,ActualNormal,Dist,ActualActor))
		return;
	if (ActualActor!=SurfaceActor || (Normal(ActualNormal) Dot SurfaceN)<0.995
		|| VSize(ActualPoint-Tangent)>0.25)
		return;
	SurfaceP = ActualPoint;
	LengthUU = TangentLength;
}


function bool ConfirmDeepWheelHit(int I, vector Attach, vector Down, float Radius,
	Actor ExpectedHit, out vector P, out vector N, out float Length)
{
	local float Align, ExactLength, Dist;
	local vector T, H, HN;
	local Actor Hit;
	if(!bConfirmDeepWheelHits || Length >= 1.0)
		return True;
	Align=-(Down Dot N);
	if(Align<0.35) return False;
	ExactLength=(((Attach-P) Dot N)-Radius)/Align;
	if(ExactLength < -2.0 || ExactLength>SuspensionMaxUU[I]) return False;
	T=Attach+Down*ExactLength-N*Radius;
	if(!class'HB2WorldQuery'.static.GroundQuery(Self,T+N*4.0,-N,8.0,True,H,HN,Dist,Hit))
		return False;
	if(Hit!=ExpectedHit || (Normal(HN) Dot N)<0.995 || VSize(H-T)>0.35)
		return False;
	P=H;
	Length=FMax(0.0,ExactLength);
	return True;
}


function bool V113RecoverWheel(int I,vector Attach,vector Down,vector LongDir,vector Axle,float Radius,out vector P,out vector N,out float Length,out Actor Surface)
{
 local int J;
 local vector Offset,H,HN,T,Q,QN;
 local float Dist,Align,L,Best,Delta;
 local Actor Hit,Verified;
 if(!bV113WheelRecovery || (-Down.Z)<0.55)return False;
 Best=100000;
 for(J=0;J<6+4*int(bV123WheelGeometry);J++)
 {
  if(J==0)Offset=(LongDir*0.55+Axle*0.35)*Radius;
  else if(J==1)Offset=(LongDir*0.55-Axle*0.35)*Radius;
  else if(J==2)Offset=(-LongDir*0.55+Axle*0.35)*Radius;
  else if(J==3)Offset=(-LongDir*0.55-Axle*0.35)*Radius;
  else if(J==4)Offset=LongDir*Radius*0.82;
  else if(J==5)Offset=-LongDir*Radius*0.82;
  else
  {
   if(Best<100000)break;
   if(J==6)Offset=(LongDir*0.78+Axle*0.48)*Radius;
   else if(J==7)Offset=(LongDir*0.78-Axle*0.48)*Radius;
   else if(J==8)Offset=(-LongDir*0.78+Axle*0.48)*Radius;
   else Offset=(-LongDir*0.78-Axle*0.48)*Radius;
  }
  if(!class'HB2WorldQuery'.static.GroundQuery(Self,Attach+Offset,Down,SuspensionMaxUU[I]+Radius+8,True,H,HN,Dist,Hit))continue;
  HN=Normal(HN);Align=-(Down Dot HN);
  if(HN.Z<0.35 || Align<0.45)continue;
  if(bV123WheelGeometry)L=Core.NativeV12WheelLength(Attach-H,Down,HN,Radius,SuspensionMaxUU[I]);
  else L=(((Attach-H) Dot HN)-Radius)/Align;
  if(L<0 || L>SuspensionMaxUU[I])continue;
  T=Attach+Down*L-HN*Radius;
  if(VSize(T-H)>Radius*0.85)continue;
  if(PrevWheelHadContact[I]==1)
  {
   Delta=Abs(LastWheelCompressRateMps[I])*52.5*FixedDt+10;
   if(PrevWheelLengthUU[I]-L>Delta)continue;
  }
  if(!class'HB2WorldQuery'.static.GroundQuery(Self,T+HN*4,-HN,8,True,Q,QN,Dist,Verified))continue;
  if(Verified!=Hit || (Normal(QN) Dot HN)<0.995 || VSize(Q-T)>0.35)continue;
  // Prefer the least compressed verified support, not a sharp false bump.
  if(SuspensionMaxUU[I]-L>=Best)continue;
  Best=SuspensionMaxUU[I]-L;Length=L;P=Q;N=Normal(QN);Surface=Hit;
 }
 return Best<100000;
}
// KWI3 speculative wheel-plane row; UCS alone decides normal impulse.
function bool KWI3PredictWheel(int I,vector Attach,vector Down,float Radius,out vector P,out vector N,out float Length,out Actor Surface)
{
 local vector H,HN,Rel,Start;
 local float Dist,Align,L,Travel,Lat;
 local Actor Hit;
 if(!bKWI3 || !bKWICandidate || !V171Enabled())return False;
 Start=Attach-Down*24;
 if(!class'HB2WorldQuery'.static.GroundQuery(Self,Start,Down,SuspensionMaxUU[I]+Radius+24+32,True,H,HN,Dist,Hit))return False;
 if(Mover(Hit)==None || !Hit.bCollideActors || !Hit.bBlockActors || VSize(HN)<0.5)return False;
 HN=Normal(HN);Align=-(Down Dot HN);
 if(Align<0.7 || HN.Z<0.45)return False;
 Rel=PointVelocityMps(class'HB2WorldQuery'.static.UUToMVec(Attach))-ContactSurfaceVelocityMps(Hit,H);
 if(VSize(ContactSurfaceVelocityMps(Hit,H))<0.05)return False;
 Travel=FClamp((-(Rel Dot HN)*FixedDt+0.5*FMax(0,-(CoreGravityMps2 Dot HN))*FixedDt*FixedDt)*52.5/Align,0,32);
 if(Travel<0.1)return False;
 L=(((Attach-H) Dot HN)-Radius)/Align;
 Lat=VSize((H+HN*Radius)-(Attach+Down*L));
 if(L < -FMin(24,Travel+2) || L>SuspensionMaxUU[I]+Travel+0.5 || Lat>Radius*0.70)return False;
 Length=FClamp(L,0,SuspensionMaxUU[I]);P=H;N=HN;Surface=Hit;
 KWI3PredictCount++;KWI3PredictTotal++;return True;
}
function bool QueryWheelContact(int i, vector BodyCenterUU)
{
	local vector AttachUU, AxisDown, Fwd, Right, Up, LongDir, Axle, Offset;
	local vector AttachVelMps, GroundMove;
	local vector HitLoc, HitNorm, BestP, BestN, Ext;
	local vector CandP[12], CandN[12];
	local float CandL[12], CandLat[12];
	local Actor CandHit[12];
	local Actor Hit, BestHit;
	local float RadiusUU, RayLengthUU, LengthUU, LatUU, HitDistUU;
	local float MinL, MaxL, BestL, BestLat, SteerRad, Cs, Ss;
	local float PhysDeltaUU, NearMin;
	local int p, NCand, CountNearMin, CountNearMax, Pick, FeatureId;
	local int CandProbe[12];
	local vector PointM, SurfaceVelM, SurfaceP, SurfaceN;
	local float CenterToSurf, HitTime;
	local string Src;
	local bool bHit,bBatch;

 local int BatchCount;

	GetAxes(Rotation, Fwd, Right, Up);
	AttachUU = BodyCenterUU + (SuspensionAttachmentUU[i] >> Rotation);
	AxisDown = Normal(SuspensionAxisBody[i] >> Rotation);
	RadiusUU = WheelRadiusUU[i];
	RayLengthUU = SuspensionMaxUU[i] + RadiusUU + 8.0;
	SteerRad = 0;
	// Wheel ground probes must use the same effective steering angle as tyre
	// forces and visual wheel geometry. Raw steering diverges at speed.
	if (i == 0 || i == 1)
		SteerRad = V14WheelSteer(i,EffectiveSteerRad());
	Cs = Cos(SteerRad);
	Ss = Sin(SteerRad);
	LongDir = Fwd * Cs + Right * Ss;
	Axle = Right * Cs - Fwd * Ss;
	// Extra footprint samples in the wheel attachment motion direction.
	// Every accepted hit still requires a valid BSP/mesh Trace and normal.
	AttachVelMps = PointVelocityMps(
		class'HB2WorldQuery'.static.UUToMVec(AttachUU));
	GroundMove = AttachVelMps - Up * (AttachVelMps Dot Up);
	if (VSize(GroundMove) > 0.50)
		GroundMove = Normal(GroundMove);
	else
		GroundMove = vect(0,0,0);
	NCand = 0;
 if((V152WheelMode==1 || V152WheelMode==2) && !bV151Shadow && !bV15Profile && !bKWICandidate)
 {
  BatchCount=7;if(VSize(GroundMove)>=0.5)BatchCount=9;
  bBatch=Core.V152WheelRays(Self,AttachUU,Normal(AxisDown)*RayLengthUU,LongDir,Axle,GroundMove,RadiusUU,BatchCount,V152BatchHit,V152BatchP,V152BatchN);
  if(!bBatch)V152Fallback++;
 }

	for (p = 0; p < 13; ++p)
	{
		if (p == 9 && (!bRefineWheelSupport || NCand > 0))
			break;
		if (p >= 7 && p < 9 && VSize(GroundMove) < 0.5)
			continue;
		if(!(bBatch && p<9 && V152WheelMode==2)){
if (p == 0)
			Offset = vect(0,0,0);
		else if (p == 1)
			Offset = LongDir * (RadiusUU * 0.55);
		else if (p == 2)
			Offset = LongDir * (RadiusUU * -0.55);
		else if (p == 3)
			Offset = Axle * (RadiusUU * 0.30);
		else if (p == 4)
			Offset = Axle * (RadiusUU * -0.30);
		else if (p == 5)
			Offset = LongDir * (RadiusUU * 0.65);
		else if (p == 6)
			Offset = LongDir * (RadiusUU * -0.65);
		else if (p == 7)
			Offset = GroundMove * (RadiusUU * 0.55);
		else if (p == 8)
			Offset = GroundMove * (RadiusUU * -0.55);
		else if (p == 9)
			Offset = (LongDir * 0.44 + Axle * 0.31) * RadiusUU;
		else if (p == 10)
			Offset = (LongDir * 0.44 - Axle * 0.31) * RadiusUU;
		else if (p == 11)
			Offset = (-LongDir * 0.44 + Axle * 0.31) * RadiusUU;
		else
			Offset = (-LongDir * 0.44 - Axle * 0.31) * RadiusUU;
		}
if(bBatch && p<9 && V152WheelMode==2)
  {
   Hit=V152BatchHit[p];bHit=(Hit!=None);
   if(bHit){HitLoc=V152BatchP[p];HitNorm=V152BatchN[p];}
  }
  else
  {
bHit = class'HB2WorldQuery'.static.GroundQuery(
			Self, AttachUU + Offset, AxisDown, RayLengthUU, True,
			HitLoc, HitNorm, HitDistUU, Hit);
		   if(bBatch && p<9 && V152WheelMode==1)
   {
    V152Compared++;
    if(Hit!=V152BatchHit[p] || (bHit && (HitLoc!=V152BatchP[p] || HitNorm!=V152BatchN[p])))
    {
     V152Mismatch++;
     if(Hit!=V152BatchHit[p])V152ActorMismatch++;
     if(bHit && HitLoc!=V152BatchP[p])V152PointMismatch++;
     if(bHit && HitNorm!=V152BatchN[p])V152NormalMismatch++;
     if(V152Mismatch<=3)Log("HB2_V152_DIFF step="$TotalStepCount$" wheel="$i$" probe="$p$" actor="$Hit$"/"$V152BatchHit[p]$" p="$HitLoc$"/"$V152BatchP[p]$" n="$HitNorm$"/"$V152BatchN[p]);
    }
   }
  }
		if (!bHit)
			continue;
		if (!AcceptWheelProbe(i, AttachUU, AxisDown, HitLoc, HitNorm,
			RadiusUU, LengthUU, LatUU))
			continue;
		if (!ConfirmDeepWheelHit(i,AttachUU,AxisDown,RadiusUU,Hit,HitLoc,HitNorm,LengthUU))
			continue;
		if (NCand >= 12)
			break;
		CandL[NCand] = LengthUU;
		CandLat[NCand] = LatUU;
		CandP[NCand] = HitLoc;
		CandN[NCand] = Normal(HitNorm);
		CandHit[NCand] = Hit;
		CandProbe[NCand] = p;
		NCand++;
	}

	Src = "none";
	Pick = -1;
	MinL = 0;
	MaxL = 0;
	if (NCand > 0)
	{
		MinL = CandL[0];
		MaxL = CandL[0];
		for (p = 1; p < NCand; ++p)
		{
			if (CandL[p] < MinL)
				MinL = CandL[p];
			if (CandL[p] > MaxL)
				MaxL = CandL[p];
		}
	}
	if (NCand > 0 && PrevWheelHadContact[i] == 1)
	{
		PhysDeltaUU = Abs(LastWheelCompressRateMps[i])
			* class'HB2WorldQuery'.static.MToUU(FixedDt) + 10.0;
		NearMin = 100000;
		for (p = 0; p < NCand; ++p)
		{
			if (Abs(CandL[p] - PrevWheelLengthUU[i]) <= PhysDeltaUU
				&& (CandN[p] Dot PrevWheelNormal[i]) > 0.50)
			{
				if (Abs(CandL[p] - PrevWheelLengthUU[i]) < NearMin)
				{
					NearMin = Abs(CandL[p] - PrevWheelLengthUU[i]);
					Pick = p;
					BestL = CandL[p];
					Src = "hold";
				}
			}
		}
	}
	if (Pick < 0 && NCand > 0)
	{
		MinL = CandL[0];
		MaxL = CandL[0];
		for (p = 1; p < NCand; ++p)
		{
			if (CandL[p] < MinL)
				MinL = CandL[p];
			if (CandL[p] > MaxL)
				MaxL = CandL[p];
		}
		CountNearMin = 0;
		CountNearMax = 0;
		for (p = 0; p < NCand; ++p)
		{
			if (CandL[p] <= MinL + 8.0)
				CountNearMin++;
			if (CandL[p] >= MaxL - 8.0)
				CountNearMax++;
		}
		if ((MaxL - MinL) > 12.0 && CountNearMax > CountNearMin)
		{
			Src = "geom_reject";
			WheelGeomGlitchCount++;
			BestL = 100000;
			for (p = 0; p < NCand; ++p)
			{
				if (CandL[p] < MaxL - 8.0)
					continue;
				if (CandL[p] < BestL)
				{
					BestL = CandL[p];
					Pick = p;
				}
			}
		}
		else
		{
			Src = "disc";
			BestL = 100000;
			for (p = 0; p < NCand; ++p)
			{
				if (CandLat[p] > RadiusUU * 0.45)
					continue;
				if (CandL[p] < BestL)
				{
					BestL = CandL[p];
					Pick = p;
				}
			}
			if (Pick < 0)
			{
				BestL = MinL;
				for (p = 0; p < NCand; ++p)
					if (CandL[p] <= MinL + 0.05)
						Pick = p;
			}
		}
	}

	if (Pick < 0)
	{
		Ext.X = 6; Ext.Y = 6; Ext.Z = 6;
		bHit = class'HB2WorldQuery'.static.SweepExtent(
			Self, AttachUU, AttachUU + AxisDown * RayLengthUU, Ext, True,
			HitLoc, HitNorm, HitTime, Hit);
		if (bHit && class'HB2WorldQuery'.static.ResolveSweepSurfacePoint(
			Self, Hit, HitLoc, HitNorm, Ext, True,
			SurfaceP, SurfaceN, CenterToSurf))
		{
			if (AcceptWheelProbe(i, AttachUU, AxisDown, SurfaceP, SurfaceN,
				RadiusUU, LengthUU, LatUU)
				&& ConfirmDeepWheelHit(i,AttachUU,AxisDown,RadiusUU,Hit,SurfaceP,SurfaceN,LengthUU))
			{
				Src = "seam_aabb";
				BestL = LengthUU;
				BestLat = LatUU;
				BestP = SurfaceP;
				BestN = Normal(SurfaceN);
				BestHit = Hit;
				Pick = 100;
			}
		}
	}

	if (Pick >= 0 && Pick < 12)
	{
		BestL = CandL[Pick];
		BestLat = CandLat[Pick];
		BestP = CandP[Pick];
		BestN = CandN[Pick];
		BestHit = CandHit[Pick];
	}

	if (Pick >= 0 && bProjectWheelTangent)
		RefineWheelSupport(i,AttachUU,AxisDown,RadiusUU,BestHit,BestP,BestN,BestL);
	if (Pick >= 0 && PrevWheelHadContact[i] == 1)
	{
		PhysDeltaUU = Abs(LastWheelCompressRateMps[i])
			* class'HB2WorldQuery'.static.MToUU(FixedDt) + 10.0;
		if(BestHit==LastWheelHitActor[i])PhysDeltaUU+=KWITravelAllowance(BestHit,BestP,AxisDown);
		if (PrevWheelLengthUU[i] - BestL > PhysDeltaUU)
		{
			NearMin = 100000;
			CountNearMin = -1;
			for (p = 0; p < NCand; ++p)
			{
				if (Abs(CandL[p] - PrevWheelLengthUU[i]) < PhysDeltaUU
					&& (CandN[p] Dot PrevWheelNormal[i]) > 0.50)
				{
					if (Abs(CandL[p] - PrevWheelLengthUU[i]) < NearMin)
					{
						NearMin = Abs(CandL[p] - PrevWheelLengthUU[i]);
						CountNearMin = p;
					}
				}
			}
			if (CountNearMin >= 0)
			{
				Pick = CountNearMin;
				BestL = CandL[Pick];
				BestLat = CandLat[Pick];
				BestP = CandP[Pick];
				BestN = CandN[Pick];
				BestHit = CandHit[Pick];
				Src = "geom_reject";
				WheelGeomGlitchCount++;
			}
			else
			{
				Pick = -1;
				Src = "geom_reject";
				WheelGeomGlitchCount++;
			}
		}
		else if (PrevWheelLengthUU[i] - BestL > 6.0)
			WheelRealImpactCount++;
	}

	if(Pick<0 && KWI3PredictWheel(i,AttachUU,AxisDown,RadiusUU,BestP,BestN,BestL,BestHit)){Pick=102;Src="kwi3_predict";}
 if(Pick<0 && V113RecoverWheel(i,AttachUU,AxisDown,LongDir,Axle,RadiusUU,BestP,BestN,BestL,BestHit))
    {
        Pick=101;Src="v113_verified";V113Recovered++;
    }
    LastWheelProbeCount[i] = NCand;
	LastWheelProbeMinL[i] = 0;
	LastWheelProbeMaxL[i] = 0;
	if (NCand > 0)
	{
		LastWheelProbeMinL[i] = MinL;
		LastWheelProbeMaxL[i] = MaxL;
	}
	LastWheelProbePick[i] = -1;
	if (Pick >= 100)
		LastWheelProbePick[i] = 99;
	else if (Pick >= 0 && Pick < 12)
		LastWheelProbePick[i] = CandProbe[Pick];

	LastWheelLengthDeltaUU[i] = 0;
	LastWheelDlRateMps[i] = 0;
	LastWheelContactSource[i] = Src;
	if (Pick >= 0)
	{
		if (PrevWheelHadContact[i] == 1)
		{
			LastWheelLengthDeltaUU[i] = BestL - PrevWheelLengthUU[i];
			if (FixedDt > 0.0001)
				LastWheelDlRateMps[i] = -class'HB2WorldQuery'.static.UUToM(
					LastWheelLengthDeltaUU[i]) / FixedDt;
		}
		if (Abs(LastWheelLengthDeltaUU[i]) > Abs(MaxWheelLengthJumpUU))
			MaxWheelLengthJumpUU = LastWheelLengthDeltaUU[i];
		LastWheelHitUU[i] = BestP;
		LastWheelNormal[i] = BestN;
		LastWheelHitActor[i] = BestHit;
		LastWheelLengthUU[i] = BestL;
		PrevWheelLengthUU[i] = BestL;
		PrevWheelNormal[i] = BestN;
		PrevWheelHadContact[i] = 1;
		PointM = class'HB2WorldQuery'.static.UUToMVec(KWIWheelPlane(BestHit,BestP));
		SurfaceVelM = ContactSurfaceVelocityMps(BestHit,BestP);
		LastWheelCompressRateMps[i] =
			(PointVelocityMps(class'HB2WorldQuery'.static.UUToMVec(AttachUU))
			- SurfaceVelM) Dot AxisDown;
		FeatureId = 1000 + i * 100 + ContactFeatureId(BestHit, True);
		if (!Core.NativeSetSuspensionHit(i, 1,
			class'HB2WorldQuery'.static.UUToM(BestL),
			PointM.X, PointM.Y, PointM.Z,
			BestN.X, BestN.Y, BestN.Z,
			SurfaceVelM.X, SurfaceVelM.Y, SurfaceVelM.Z,
			FeatureId))
		{
			SuspensionHitFailureCount++;
			return False;
		}
		return True;
	}

	// A lost hit must not keep its old world-space contact position:
	// debug suspension rays otherwise span entire valleys after rollover.
	LastWheelHitUU[i] = vect(0,0,0);
	LastWheelHitActor[i] = None;
	LastWheelLengthUU[i] = SuspensionMaxUU[i];
	LastWheelNormal[i] = vect(0,0,0);
	LastWheelCompressRateMps[i] = 0;
	PrevWheelHadContact[i] = 0;
	if (!Core.NativeSetSuspensionHit(i, 0,
		class'HB2WorldQuery'.static.UUToM(SuspensionMaxUU[i]),
		0, 0, 0, 0, 0, 0, 0, 0, 0, 1000 + i * 100))
		SuspensionHitFailureCount++;
	return False;
}

function V153ProbeWheel(int I,vector BodyCenterUU)
{
 local vector F,R,U,D,P,Q,Counts,Details;
 local float L,Steer;
 GetAxes(Rotation,F,R,U);
 D=Normal(SuspensionAxisBody[I] >> Rotation);
 L=LastWheelLengthUU[I];
 if(L<0.5 && PrevWheelHadContact[I]==0)L=SuspensionRestUU[I];
 P=BodyCenterUU+(SuspensionAttachmentUU[I] >> Rotation)+D*L;
 if(I==0 || I==1)Steer=V14WheelSteer(I,EffectiveSteerRad());
 F=F*Cos(Steer)+R*Sin(Steer);
 Q=Core.V153WheelProbe(Self,P,F,U,WheelRadiusUU[I],WheelHalfWidthUU(I),Counts,Details,None);
 V153Samples++;
 if(Q.X<0){V153Bad++;return;}
 V153Counts+=Counts;V153MoverContacts+=int(Details.X);
 V153Unknown+=int(Details.Y);V153Tested+=int(Details.Z);
 V153MeshCandidates+=int(Q.Y);V153TerrainCandidates+=int(Q.Z);
 if(Q.X>0){V153Touched++;V153PeakUU=FMax(V153PeakUU,Q.X);}
}
// Deliberate arcade recovery, not collision detection. Pose is never
// overwritten. Only finite, bounded velocity changes enter the normal solver.
function bool V157SetVelocity(vector V,vector W)
{
 return Core.NativeSetRigidState(Core.OutPosX_m,Core.OutPosY_m,Core.OutPosZ_m,
  V.X,V.Y,V.Z,Core.OutQuatW,Core.OutQuatX,Core.OutQuatY,Core.OutQuatZ,W.X,W.Y,W.Z);
}
function bool V157GroundNear(vector P,float ExtZ)
{
 local vector H,N;
 local Actor A;
 A=Trace(H,N,P-vect(0,0,1)*(ExtZ+32),P,True,vect(0,0,0),True,0,class'HB2WorldQuery'.static.VehicleTraceFlags(True));
 return A!=None && A!=Self && N.Z>=0.45 && (A==Level || A.bStatic || A.IsA('Mover'));
}
function bool V157RoomAbove(vector P,vector X,vector Y,vector Z,float Rise)
{
 local vector H,N,E,Q;
 local int I;
 // Conservative upper envelope of hull rotation. No teleport even if
 // this sparse clearance query misses an obstacle.
 E.X=Abs(X.X)*ChassisHalfUU.X+Abs(Y.X)*ChassisHalfUU.Y+Abs(Z.X)*ChassisHalfUU.Z;
 E.Y=Abs(X.Y)*ChassisHalfUU.X+Abs(Y.Y)*ChassisHalfUU.Y+Abs(Z.Y)*ChassisHalfUU.Z;
 E.Z=Abs(X.Z)*ChassisHalfUU.X+Abs(Y.Z)*ChassisHalfUU.Y+Abs(Z.Z)*ChassisHalfUU.Z;
 for(I=0;I<5;I++){
  Q=P;
  if(I==1)Q.X+=E.X*0.65;else if(I==2)Q.X-=E.X*0.65;
  else if(I==3)Q.Y+=E.Y*0.65;else if(I==4)Q.Y-=E.Y*0.65;
  Q.Z+=E.Z+3;
  if(Trace(H,N,Q+vect(0,0,1)*Rise,Q,True,vect(0,0,0),True,0,class'HB2WorldQuery'.static.VehicleTraceFlags(True))!=None)return False;
 }
 return True;
}
function V157Finish(bool bOK)
{
 bV157Righting=False;V157StillSteps=0;V157RunSteps=0;V157Cooldown=240;
 if(bOK)V157Success++;else V157Abort++;
 Log("HB2_V157_FINISH body="$Self$" ok="$bOK$" attempts="$V157Attempts$" success="$V157Success$" abort="$V157Abort);
}
// Bounded per-body flight recorder. No traces or solver writes.
function V158Begin()
{
 local int I;
 bV158Sample=False;
 if(!bV158Recorder || bArmorDestroyed || Core==None || (V158Events>=12 && V158Post==0))return;
 if(CrushDriver==None && (ExternalSeat==None || ExternalSeat.Driver==None) && !bDriverActive && V158Post==0 && !bV158Manual){
  V158Size=0;V158Head=0;V158Stall=0;return;
 }
 bV158Sample=True;V158Slot=V158Head;V158Seq++;
 V158RowCount[V158Slot]=0;V158VolumeCount[V158Slot]=0;V159ImpulseCount[V158Slot]=0;V159LegacyCount[V158Slot]=0;V158WheelCount[V158Slot]=WheelCount;V158ActiveResult=vect(0,0,0);V158HullResult=vect(0,0,0);V158CCDResult=vect(0,0,0);
 for(I=0;I<6;I++){V158StateLines[V158Slot*6+I]="";V158RawLength[I]=-1;}
 V158GuardBefore=V134Applied;V158HullBefore=V154HullApplied;V158CCDBefore=V154CCDApplied;V158RightBefore=V157Attempts;
 V158State(0);
 if(V158VolumeLines.Size()!=1440)V158VolumeLines.SetSize(1440);
 if(V159ImpulseLines.Size()!=2160)V159ImpulseLines.SetSize(2160);
 if(V159LegacyLines.Size()!=960)V159LegacyLines.SetSize(960);
 Core.V158RecordRows(True);
}
function V158State(int Phase)
{
 local int I;
 if(!bV158Sample)return;
 if(Phase==2){
  V159LegacyCount[V158Slot]=Core.V159ReadLegacy(V158Data);
  for(I=0;I<V159LegacyCount[V158Slot];I++)
   V159LegacyLines[V158Slot*16+I]=" rowFeatureWarm="$V158Data[I*8]$" kMassLambda="$V158Data[I*8+1]$" vnTarget="$V158Data[I*8+2]$" j0="$V158Data[I*8+3]$" j1="$V158Data[I*8+4]$" tangentNs="$V158Data[I*8+5]$" impulseNs="$V158Data[I*8+6]$" pUU="$V158Data[I*8+7];
 }
 V158StateLines[V158Slot*6+Phase]=" phase="$Phase
  $" p="$Core.OutPosX_m$","$Core.OutPosY_m$","$Core.OutPosZ_m
  $" v="$Core.OutVelX_mps$","$Core.OutVelY_mps$","$Core.OutVelZ_mps
  $" w="$Core.OutAngX_radps$","$Core.OutAngY_radps$","$Core.OutAngZ_radps
  $" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ;
}
function V158Contact(vector P,vector N,float Pen,Actor Hit,int Feature,float Mu)
{
 local int I;
 if(!bV158Sample)return;
 I=V158RowCount[V158Slot];if(I>=16)return;
 V158Rows[V158Slot*16+I]=" row="$I$" feature="$Feature$" actor="$Hit$" pUU="$P$" n="$N$" penUU="$Pen$" mu="$Mu;
 if(Hit==Level && HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV160Unified)V158Rows[V158Slot*16+I]=V158Rows[V158Slot*16+I]$" faceAudit="$Core.V160Face(Self,P,N);
 V158RowCount[V158Slot]++;
}
function V158DumpSlot(int S,int Event)
{
 local int I;
 local string K;
 K=" event="$Event$" "$V158Frame[S];
 Log("HB2_FR_FRAME"$K);
 // Frame and individual records share body and sequence, never a long combined line.
 K=" event="$Event$" "$Left(V158Frame[S],InStr(V158Frame[S]," t="));
 for(I=0;I<6;I++)if(V158StateLines[S*6+I]!="")Log("HB2_FR_STATE"$K$V158StateLines[S*6+I]);
 for(I=0;I<V158WheelCount[S];I++)Log("HB2_FR_WHEEL"$K$V158WheelLines[S*6+I]);
 for(I=0;I<V158RowCount[S];I++)Log("HB2_FR_CONTACT"$K$V158Rows[S*16+I]);
 for(I=0;I<V158VolumeCount[S];I++)Log("HB2_FR_VOLUME"$K$V158VolumeLines[S*24+I]);
 for(I=0;I<V159ImpulseCount[S];I++)Log("HB2_FR_IMPULSE"$K$V159ImpulseLines[S*36+I]);
 for(I=0;I<V159LegacyCount[S];I++)Log("HB2_FR_LEGACY"$K$V159LegacyLines[S*16+I]);
}
function V158End()
{
 local int I,S,J,Reason;
 local float Speed,Loss,OmegaJump;
 local vector V,W;
 if(!bV158Sample)return;
 V158State(5);
 V.X=Core.OutVelX_mps;V.Y=Core.OutVelY_mps;V.Z=Core.OutVelZ_mps;
 W.X=Core.OutAngX_radps;W.Y=Core.OutAngY_radps;W.Z=Core.OutAngZ_radps;
 Speed=VSize(V);Loss=VSize(P13VelPreM)-Speed;OmegaJump=VSize(W-P13OmegaPre);
 if(Abs(LastGas)>0.45 && Speed<0.8 && (ContactCount>0 || WheelObstacleContactCount>0))V158Stall++;else V158Stall=0;
 if(bV158Manual)Reason=Reason|1;
 if(LastMaxPenUU>=3.0)Reason=Reason|2;
 if((ContactCount>0 || WheelObstacleContactCount>0) && (Loss>0.6 || OmegaJump>0.65))Reason=Reason|4;
 if(V158Stall==20)Reason=Reason|8;
 if(V134Applied>V158GuardBefore || V154HullApplied>V158HullBefore || V154CCDApplied>V158CCDBefore)Reason=Reason|16;
 if(V157Attempts>V158RightBefore)Reason=Reason|32;
 if(V158ActiveResult.X>0 && (Loss>0.6 || OmegaJump>0.65))Reason=Reason|64;
 V158Frame[V158Slot]="body="$Self$" seq="$V158Seq$" t="$Level.TimeSeconds$" step="$TotalStepCount$" dt="$FixedDt
  $" gas="$LastGas$" steer="$LastSteer$" brake="$LastBrake$" appliedSteer="$LastEffectiveSteerRad
  $" speed="$Speed$" loss="$Loss$" dOmega="$OmegaJump$" support="$WheelContactCount$" hull="$ContactCount$" wheelObstacle="$WheelObstacleContactCount
  $" penUU="$LastMaxPenUU$" hit="$LastHitActor$" kind="$LastHitKind$" mode="$LastChassisContactMode
  $" toi="$LastSweepHitTime$" point="$LastApplyPointUU$" normal="$LastContactNormal
  $" guard="$(V134Applied-V158GuardBefore)$" hullFix="$(V154HullApplied-V158HullBefore)$" ccd="$(V154CCDApplied-V158CCDBefore)
  $" righting="$bV157Righting$" reason="$Reason$" yawF="$LastFrontTireYawNm$" yawR="$LastRearTireYawNm$" active="$V158ActiveResult$" hullResult="$V158HullResult$" wheelCCD="$V158CCDResult$" pgs="$Core.V160Stats(4)$" energyJ="$Core.V160Stats(6)$" balanceJNsNms="$Core.V160Stats(7);
 for(I=0;I<WheelCount;I++){
  V158WheelLines[V158Slot*6+I]=" i="$I$" support="$PrevWheelHadContact[I]$" rawUU="$V158RawLength[I]
   $" solvedUU="$LastWheelLengthUU[I]$" visualUU="$VisualWheelLengthUUAt(I)$" minUU="$V155HardMinUU(I)
   $" actor="$LastWheelHitActor[I]$" src="$LastWheelContactSource[I]$" pick="$LastWheelProbePick[I]$" candidates="$LastWheelProbeCount[I]
   $" pUU="$LastWheelHitUU[I]$" n="$LastWheelNormal[I]$" rate="$LastWheelCompressRateMps[I]
   $" loadN="$WheelLoadAt(I)$" springN="$LastWheelSpringN[I]$" damperN="$LastWheelDamperN[I]
   $" fx="$LastTireFx[I]$" fy="$LastTireFy[I]$" slip="$LastTireSlipAngleRad[I]$" vl="$LastTireVLong[I]$" vt="$LastTireVLat[I]$" muUse="$LastTireMuUtil[I];
 }
 V158Head=(V158Head+1)%60;V158Size=Min(60,V158Size+1);
 if(V158Cooldown>0)V158Cooldown--;
 if(V158Post>0){
  V158DumpSlot(V158Slot,V158Events);V158Post--;
  if(V158Post==0){Log("HB2_FR_END body="$Self$" event="$V158Events$" seq="$V158Seq);V158Cooldown=180;}
 }else if(Reason!=0 && V158Events<12 && (V158Cooldown==0 || bV158Manual)){
  V158Events++;
  Log("HB2_FR_BEGIN body="$Self$" event="$V158Events$" trigger="$Reason$" seq="$V158Seq$" pre="$V158Size);
  S=(V158Head+60-V158Size)%60;
  for(J=0;J<V158Size;J++)V158DumpSlot((S+J)%60,V158Events);
  V158Post=60;
 }
 Core.V158RecordRows(False);bV158Manual=False;bV158Sample=False;
}
function V157Assist(float DT)
{
 local vector P,V,W,X,Y,Z,Axis,Goal,D;
 local rotator R;
 local float U,ExtZ,Rate,Before,Reduce,Err;
 local bool bOccupied,bRear,bFront;
 if(V157Mask==0 || !bSuspensionEnabled || !ModernVehicleProfileActive() || bArmorDestroyed || Core==None)return;
 R.Yaw=int(Core.OutYaw_rad*10430.3783505);R.Pitch=int(-Core.OutPitch_rad*10430.3783505);R.Roll=int(-Core.OutRoll_rad*10430.3783505);
 GetAxes(R,X,Y,Z);
 U=Z.Z;
 P.X=Core.OutPosX_m*52.5;P.Y=Core.OutPosY_m*52.5;P.Z=Core.OutPosZ_m*52.5;
 V.X=Core.OutVelX_mps;V.Y=Core.OutVelY_mps;V.Z=Core.OutVelZ_mps;
 W.X=Core.OutAngX_radps;W.Y=Core.OutAngY_radps;W.Z=Core.OutAngZ_radps;
 ExtZ=Abs(X.Z)*ChassisHalfUU.X+Abs(Y.Z)*ChassisHalfUU.Y+Abs(Z.Z)*ChassisHalfUU.Z;
 bOccupied=(CrushDriver!=None || (ExternalSeat!=None && ExternalSeat.Driver!=None) || bDriverActive);
 if(V157Cooldown>0)V157Cooldown--;
 if(bV157Righting){
  V157RunSteps++;
  if(!bOccupied || V157RunSteps>120 || P.Z-V157StartZ>105){V157Finish(False);return;}
  if(U>0.88){V157Finish(True);return;}
  Axis=Z Cross vect(0,0,1);
  if(VSize(Axis)<0.12)Axis=V157FlipAxis;else Axis=Normal(Axis);
  // Damped angular-rate servo, preserves yaw rather than setting rotation.
  Err=Atan(VSize(Z Cross vect(0,0,1))/FMax(0.001,Abs(U)));
  if(U<0)Err=3.14159265-Err;
  Goal=Axis*FMin(2.9,Err*3.0)+vect(0,0,1)*FClamp(W.Z,-0.5,0.5);
  D=Goal-W;
  if(VSize(D)>7.5*DT)D=Normal(D)*7.5*DT;
  W+=D;
  // Brief lift to clear the roof/side. No sustained flight or horizontal thrust.
  if(V157RunSteps<=36 && U<0.7 && P.Z-V157StartZ<75){
   if(V157RunSteps%6==1 && !V157RoomAbove(P,X,Y,Z,75)){V157Finish(False);return;}
   V.Z=FMax(V.Z,FMin(2.8,V.Z+12.0*DT));
  }
  if(!V157SetVelocity(V,W))V157Finish(False);
  return;
 }
 if((V157Mask&1)!=0 && V157Cooldown==0 && bOccupied && U<0.30 && VSize(V)<1.25 && VSize(W)<1.25){
  // Floor proximity is checked only after a sustained slow, tipped state.
  V157StillSteps++;
  if(V157StillSteps>=60){
   V157StillSteps=0;
   if(V157GroundNear(P,ExtZ) && V157RoomAbove(P,X,Y,Z,90)){
    V157FlipAxis=Normal(X);if(Abs(V157FlipAxis.Z)>0.8)V157FlipAxis=Normal(Y);
    bV157Righting=True;V157RunSteps=0;V157StartZ=P.Z;V157Attempts++;
    V.Z=FMax(V.Z,2.4);
    if(!V157SetVelocity(V,W)){V157Finish(False);return;}
    Log("HB2_V157_START body="$Self$" step="$TotalStepCount$" up="$U$" pos="$P);
    return;
   }
   V157Cooldown=60;
  }
 }else V157StillSteps=0;
 // Optional four-wheel pitch guard: attenuate newly generated nose-up angular velocity when
 // rear wheels are loaded, front wheels unloaded, and the nose already rises.
 // Do not touch uphill static pitch, free flight, landing or yaw.
 if((V157Mask&2)==0 || WheelCount!=4 || UsesSplitBulldog() || ChassisProfile!="p15_vehicle" || !bOccupied || U<0.65 || X.Z<0.22 || Abs(LastGas)<0.15)return;
 bRear=PrevWheelHadContact[2]!=0 && PrevWheelHadContact[3]!=0;
 bFront=PrevWheelHadContact[0]!=0 || PrevWheelHadContact[1]!=0;
 if(!bRear || bFront || WheelContactCount<2)return;
 Rate=-(W Dot Y);Before=-(P13OmegaPre Dot Y);
 if(Rate<1.10 || Rate-Before<0.12)return;
 Reduce=FMin(0.28,FMin(Rate-0.8,(Rate-Before)*0.55));
 if(Reduce<=0)return;
 W+=Y*Reduce;
 if(V157SetVelocity(V,W)){
  V157PitchEvents++;V157PeakNose=FMax(V157PeakNose,Rate);
  if(V157PitchEvents<=8 || V157PitchEvents%60==0)Log("HB2_V157_NOSE body="$Self$" before="$Rate$" after="$(Rate-Reduce)$" events="$V157PitchEvents);
 }
}
function V154ActiveStep(float DT)
{
 local int I;
 local float Steer;
 local vector A,B;
 if(!bV154Active || !bSuspensionEnabled || !ModernVehicleProfileActive() || bArmorDestroyed)return;
 if(HB2TestGame(Level.Game)!=None){Core.V159Enable(HB2TestGame(Level.Game).bV159Topology);Core.V160Enable(HB2TestGame(Level.Game).bV160Unified);}
 if((V154Mask&6)!=0)A=Core.V154HullStep(Self,(V154Mask&2)!=0 && TotalStepCount%6==0,(V154Mask&4)!=0);
 if(bV158Sample)V158HullResult=A;if(A.X==1)V154HullApplied++;
 if(A.X==2)V154CCDApplied++;if((V154Mask&1)==0)return;
 V154Specs.SetSize(WheelCount);
 V154Lengths.SetSize(WheelCount);V154SupportNormals.SetSize(WheelCount);
 for(I=0;I<WheelCount;I++){
  Steer=0;if(I<2)Steer=V14WheelSteer(I,LastEffectiveSteerRad);
  V154Specs[I].X=WheelRadiusUU[I];V154Specs[I].Y=WheelHalfWidthUU(I);V154Specs[I].Z=Steer;
  V154Lengths[I].X=LastWheelLengthUU[I];V154Lengths[I].Y=PrevWheelHadContact[I];V154Lengths[I].Z=0;if(V155ArchMode>0)V154Lengths[I].Z=V155HardMinUU(I);V154SupportNormals[I]=LastWheelNormal[I];
 }
 if((V154Mask&8)!=0){A=Core.V154WheelCCD(Self,DT,WheelCount,V154Specs,V154Lengths);if(bV158Sample)V158CCDResult=A;}
 if(bV158Sample)Core.V158RecordRows(True);
 B=Core.V154ActiveStep(Self,DT,WheelCount,V154Specs,V154Lengths,V154SupportNormals,V155ArchMode);
 if(bV158Sample){
  V158ActiveResult=B;
  V158VolumeCount[V158Slot]=Core.V158ReadRows(V158Data);
  for(I=0;I<V158VolumeCount[V158Slot];I++)
   V158VolumeLines[V158Slot*24+I]=" row="$I$" pUU="$V158Data[I*4]$" n="$V158Data[I*4+1]$" wheelKindPrimitive="$V158Data[I*4+2]$" spherePenDepthUU="$V158Data[I*4+3];
  V159ImpulseCount[V158Slot]=Core.V159ReadImpulses(V158Data);
  for(I=0;I<V159ImpulseCount[V158Slot];I++)
   V159ImpulseLines[V158Slot*36+I]=" rowWheelKind="$V158Data[I*8]$" kMassLambda="$V158Data[I*8+1]$" jvSplit="$V158Data[I*8+2]$" j0="$V158Data[I*8+3]$" j1="$V158Data[I*8+4]$" j2="$V158Data[I*8+5]$" j3="$V158Data[I*8+6]$" impulseNs="$V158Data[I*8+7]$" targetEnabledGap="$V158Data[V159ImpulseCount[V158Slot]*8+I];
  Core.V158RecordRows(False);
 }
 if(B.X<0){V154Bad++;return;}
 for(I=0;I<WheelCount;I++)LastWheelLengthUU[I]=V154Lengths[I].X;
 V154PeakUU=FMax(V154PeakUU,B.Y);
}
function V154Report()
{
 local vector A,B,C,D,E,F,G;
 if(!bV154Active)return;
 A=Core.V154ActiveStats(0);B=Core.V154ActiveStats(1);C=Core.V154ActiveStats(2);D=Core.V154ActiveStats(3);E=Core.V154ActiveStats(4);F=Core.V154ActiveStats(5);G=Core.V154ActiveStats(6);
 Log("HB2_V154_ACTIVE body="$Self$" steps="$TotalStepCount$" calls="$int(A.X)$" rows="$int(A.Y)$" impulses="$int(A.Z)$" split="$int(B.X)$" rejected="$int(B.Y)$" unknown="$int(B.Z)$" hull="$int(C.X)$" ccd="$int(C.Y)$" bad="$V154Bad$" peakUU="$V154PeakUU$" bvhBuilds="$int(D.X)$" bvhQueries="$int(D.Y)$" bvhCandidates="$int(D.Z)$" bvhFull="$int(E.X)$" wheelCCDChecks="$int(F.X)$" wheelCCDHits="$int(F.Y)$" wheelCCDUnknown="$int(F.Z));
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV159Topology)Log("HB2_V159_TOPOLOGY body="$Self$" smooth="$Core.V159Stats(0)$" sharpUnknown="$Core.V159Stats(1)$" weldRemove="$Core.V159Stats(2));
 if(HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV160Unified)Log("HB2_V160_GEOM body="$Self$" smooth="$Core.V160Stats(0)$" sharpUnknown="$Core.V160Stats(1)$" terrainMeshFaceUnknown="$Core.V160Stats(2)$" pgsCallsBadPeak="$Core.V160Stats(3)$" splitFace="$Core.V160Stats(5));
 if(V155ArchMode>0)Log("HB2_V155_STOP body="$Self$" mode="$V155ArchMode$" steps="$TotalStepCount$" samples="$int(G.X)$" rows="$int(G.Y)$" maxBelowUU="$G.Z);
}
function V153Report()
{
 if(!bV153WheelShadow)return;
 Log("HB2_V153_SHADOW body="$Self$" steps="$TotalStepCount$" samples="$V153Samples$" touched="$V153Touched$" bsp="$int(V153Counts.X)$" mesh="$int(V153Counts.Y)$" terrain="$int(V153Counts.Z)$" mover="$V153MoverContacts$" unknown="$V153Unknown$" tested="$V153Tested$" meshCandidates="$V153MeshCandidates$" terrainCandidates="$V153TerrainCandidates$" bad="$V153Bad$" peakUU="$V153PeakUU);
}
function GatherSuspensionHits(vector BodyCenterUU)
{
	local int i;
	local bool bWasSupported, bIsSupported;
	local vector PreviousHit;
	local float PreviousLengthUU, SpeedMps;
	local string Transition;

	Core.NativeClearSuspensionHits();
	WheelContactCount = 0;KWI3PredictCount=0;KWI3GeomMoverCount=0;
	for (i = 0; i < WheelCount; ++i)
	{
		bWasSupported = PrevWheelHadContact[i] == 1;
		PreviousHit = LastWheelHitUU[i];
		PreviousLengthUU = LastWheelLengthUU[i];
		bIsSupported = QueryWheelContact(i, BodyCenterUU);
  if(bV153WheelShadow && (TotalStepCount+1)%6==0)V153ProbeWheel(i,BodyCenterUU);
		if (bIsSupported){WheelContactCount++;if(Mover(LastWheelHitActor[i])!=None)KWI3GeomMoverCount++;}
		if (bWasSupported != bIsSupported && bDiagnosticLog
			&& WheelContactTransitionLogCount < 400
			&& Level.TimeSeconds >= NextWheelContactTransitionLogTime[i])
		{
			WheelContactTransitionLogCount++;
			NextWheelContactTransitionLogTime[i] = Level.TimeSeconds + 0.20;
			if (bIsSupported)
				Transition = "regain";
			else
				Transition = "lost";
			SpeedMps = Sqrt(Core.OutVelX_mps * Core.OutVelX_mps
				+ Core.OutVelY_mps * Core.OutVelY_mps
				+ Core.OutVelZ_mps * Core.OutVelZ_mps);
			Log("HB2_WHEEL_TRANSITION kind="$Transition
				$" t="$Level.TimeSeconds$" step="$TotalStepCount
				$" i="$i$" speedMps="$SpeedMps
				$" gas="$LastGas$" steer="$LastSteer
				$" yaw="$Core.OutYaw_rad
				$" pitch="$Core.OutPitch_rad$" roll="$Core.OutRoll_rad
				$" wx="$Core.OutAngX_radps$" wy="$Core.OutAngY_radps
				$" wz="$Core.OutAngZ_radps
				$" com="$BodyCenterUU$" previousHit="$PreviousHit
				$" prevLengthUU="$PreviousLengthUU
				$" nowSource="$LastWheelContactSource[i]
				$" newHit="$LastWheelHitUU[i]
				$" prevChassisN="$ContactCount
				$" prevPenUU="$LastMaxPenUU);
		}
	}
	if (WheelContactCount == WheelCount-1)
		SuspensionThreeContactStepCount++;
	if (WheelContactCount < WheelCount)
		SuspensionContactLossStepCount++;
}

function V137RecordJounce()
{
 local int I;
 local float Overtravel;
 if(!bV13Diagnostic || !bV137VisualTravel || ChassisProfile!="p15_vehicle")return;
 for(I=0;I<WheelCount;I++)
 {
  if(PrevWheelHadContact[I]!=1)continue;
  Overtravel=SuspensionMinUU[I]-LastWheelLengthUU[I];
  if(Overtravel<=0.01)continue;
  V137OvertravelSamples++;
  V137PeakOvertravelUU=FMax(V137PeakOvertravelUU,Overtravel);
  V137PeakBumpLoadN=FMax(V137PeakBumpLoadN,WheelLoadAt(I));
 }
 if(TotalStepCount%60==0)Log("HB2_V137_JOUNCE body="$Self$" step="$TotalStepCount$" samples="$V137OvertravelSamples$" peakOvertravelUU="$V137PeakOvertravelUU$" peakLoadN="$V137PeakBumpLoadN);
}
function CaptureWheelForceTelemetry()
{
	local int i;
	local float BelowMinM;
	for (i = 0; i < WheelCount; ++i)
	{
		LastWheelSpringN[i] = WheelSpringNAt(i);
		LastWheelDamperN[i] = WheelDamperNAt(i);
		LastWheelBumpN[i] = 0;
		if (PrevWheelHadContact[i] == 1 && LastWheelLengthUU[i] < SuspensionMinUU[i])
		{
			BelowMinM = class'HB2WorldQuery'.static.UUToM(
				SuspensionMinUU[i] - LastWheelLengthUU[i]);
			LastWheelBumpN[i] = SuspensionBumpStopNpm[i] * BelowMinM;
		}
	}
}

function ResetRideMetrics()
{
	MaxVertAccelMps2 = 0;
	MaxRollAccelRadps2 = 0;
	MaxVertAccelStep = 0;
	MaxRollAccelStep = 0;
	MaxVertAccelCause = "none";
	MaxRollAccelCause = "none";
	MaxVertAccelWheel = -1;
	MaxRollAccelWheel = -1;
	LastRideCause = "none";
	LastVertAccelMps2 = 0;
	LastRollAccelRadps2 = 0;
	LastChassisJnN = 0;
}

function string ClassifyRideCause()
{
	local int i, Worst;
	local float Spread, AbsDL, MaxBump, MaxAbsDamp, MaxAbsDL, MaxSpread;
	local float MaxAbsSpring, DlRateGap;

	MaxBump = 0;
	MaxAbsDamp = 0;
	MaxAbsDL = 0;
	MaxSpread = 0;
	MaxAbsSpring = 0;
	DlRateGap = 0;
	Worst = 0;
	for (i = 0; i < WheelCount; ++i)
	{
		AbsDL = Abs(LastWheelLengthDeltaUU[i]);
		Spread = LastWheelProbeMaxL[i] - LastWheelProbeMinL[i];
		if (LastWheelBumpN[i] > MaxBump)
		{
			MaxBump = LastWheelBumpN[i];
			Worst = i;
		}
		if (Abs(LastWheelDamperN[i]) > MaxAbsDamp)
			MaxAbsDamp = Abs(LastWheelDamperN[i]);
		if (Abs(LastWheelSpringN[i]) > MaxAbsSpring)
			MaxAbsSpring = Abs(LastWheelSpringN[i]);
		if (AbsDL > MaxAbsDL)
		{
			MaxAbsDL = AbsDL;
			Worst = i;
		}
		if (Spread > MaxSpread)
			MaxSpread = Spread;
		if (Abs(LastWheelDlRateMps[i] - LastWheelCompressRateMps[i]) > DlRateGap)
			DlRateGap = Abs(LastWheelDlRateMps[i] - LastWheelCompressRateMps[i]);
	}
	MaxVertAccelWheel = Worst;
	if (ContactCount > 0 && Abs(LastChassisJnN) > 800 && LastMaxPenUU > 0.40)
		return "chassis";
	if (MaxAbsDL > 6.0 && MaxSpread > 12.0)
		return "geom";
	if (MaxAbsDL > 8.0 && DlRateGap > 2.0)
		return "geom";
	if (MaxBump > 2500.0)
		return "bump";
	if (MaxAbsDamp > MaxAbsSpring * 1.40 && MaxAbsDamp > 6000.0 && MaxAbsDL < 4.0)
		return "damper";
	if (MaxAbsDL > 4.0)
		return "impact";
	return "none";
}

function LogRideIfNeeded()
{
	local int i;
	local HB2TestGame G;
	local vector ComUU, J, QuatInv, WBody, TBody;
	local float KeLin, KeAng, Ixx, Iyy, Izz;

	G = HB2TestGame(Level.Game);
	if (!bLogRide && (G == None || !G.bP24))
		return;
	if (!bLogRide)
		return;

	P13VelPostM.X = Core.OutVelX_mps;
	P13VelPostM.Y = Core.OutVelY_mps;
	P13VelPostM.Z = Core.OutVelZ_mps;
	P13OmegaPost.X = Core.OutAngX_radps;
	P13OmegaPost.Y = Core.OutAngY_radps;
	P13OmegaPost.Z = Core.OutAngZ_radps;
	LastVertAccelMps2 = (P13VelPostM.Z - P13VelPreM.Z) / FixedDt;
	LastRollAccelRadps2 = (P13OmegaPost.X - P13OmegaPre.X) / FixedDt;
	J = (P13VelPostM - P13VelPreM) * MassKg;
	LastChassisJnN = 0;
	if (ContactCount > 0 && VSize(LastContactNormal) > 0.5)
		LastChassisJnN = J Dot LastContactNormal;
	KeLin = 0.5 * MassKg * (P13VelPostM Dot P13VelPostM);
	Ixx = BoxInertiaKgM2(0);
	Iyy = BoxInertiaKgM2(1);
	Izz = BoxInertiaKgM2(2);
	// Rotate world omega into body coordinates using the native unit quaternion.
	QuatInv.X=-Core.OutQuatX; QuatInv.Y=-Core.OutQuatY; QuatInv.Z=-Core.OutQuatZ;
	TBody=2*(QuatInv Cross P13OmegaPost);
	WBody=P13OmegaPost+Core.OutQuatW*TBody+(QuatInv Cross TBody);
	KeAng=0.5*(Ixx*WBody.X*WBody.X+Iyy*WBody.Y*WBody.Y+Izz*WBody.Z*WBody.Z);
	LastKeJ = KeLin + KeAng;
	LastRideCause = ClassifyRideCause();
	if (Abs(LastVertAccelMps2) >= Abs(MaxVertAccelMps2))
	{
		MaxVertAccelMps2 = LastVertAccelMps2;
		MaxVertAccelStep = TotalStepCount;
		MaxVertAccelCause = LastRideCause;
		MaxVertAccelWheel = MaxVertAccelWheel;
	}
	if (Abs(LastRollAccelRadps2) >= Abs(MaxRollAccelRadps2))
	{
		MaxRollAccelRadps2 = LastRollAccelRadps2;
		MaxRollAccelStep = TotalStepCount;
		MaxRollAccelCause = LastRideCause;
		MaxRollAccelWheel = MaxVertAccelWheel;
	}

	ComUU.X = class'HB2WorldQuery'.static.MToUU(Core.OutPosX_m);
	ComUU.Y = class'HB2WorldQuery'.static.MToUU(Core.OutPosY_m);
	ComUU.Z = class'HB2WorldQuery'.static.MToUU(Core.OutPosZ_m);
	Log("HB2_P24 SUB tag="$LastRideTag$" step="$TotalStepCount
		$" az="$LastVertAccelMps2$" rollAcc="$LastRollAccelRadps2
		$" ke="$LastKeJ$" com="$ComUU
		$" ypr="$Core.OutYaw_rad$","$Core.OutPitch_rad$","$Core.OutRoll_rad
		$" w="$P13OmegaPost
		$" v="$P13VelPostM
		$" wheels="$WheelContactCount$" chassisN="$ContactCount
		$" chassisSkip="$LastChassisSkipCount
		$" penUU="$LastMaxPenUU$" Jn="$LastChassisJnN
		$" cause="$LastRideCause);
	for (i = 0; i < WheelCount; ++i)
	{
		Log("HB2_P24 W tag="$LastRideTag$" step="$TotalStepCount$" i="$i
			$" probe="$LastWheelProbePick[i]$" nCand="$LastWheelProbeCount[i]
			$" Lmin="$LastWheelProbeMinL[i]$" Lmax="$LastWheelProbeMaxL[i]
			$" L="$LastWheelLengthUU[i]$" dL="$LastWheelLengthDeltaUU[i]
			$" rate="$LastWheelCompressRateMps[i]$" dLrate="$LastWheelDlRateMps[i]
			$" spr="$LastWheelSpringN[i]$" damp="$LastWheelDamperN[i]
			$" bump="$LastWheelBumpN[i]$" N="$WheelLoadAt(i)
			$" src="$LastWheelContactSource[i]
			$" n="$LastWheelNormal[i]$" hit="$LastWheelHitUU[i]
			$" st="$WheelStatusAt(i));
	}
}

function LogWheelContactIfNeeded()
{
	local int i;
	local HB2TestGame G;
	G = HB2TestGame(Level.Game);
	if (!bLogWheelContact && (G == None || !G.bP23))
		return;
	for (i = 0; i < WheelCount; ++i)
	{
		if (!bLogWheelContact && Abs(LastWheelLengthDeltaUU[i]) < 6.0)
			continue;
		Log("HB2_P23 WHEEL i="$i
			$" L="$LastWheelLengthUU[i]$" dL="$LastWheelLengthDeltaUU[i]
			$" rate="$LastWheelCompressRateMps[i]
			$" n="$LastWheelNormal[i]
			$" springN="$LastWheelSpringN[i]$" damperN="$LastWheelDamperN[i]
			$" N="$WheelLoadAt(i)$" src="$LastWheelContactSource[i]
			$" hitUU="$LastWheelHitUU[i]$" status="$WheelStatusAt(i));
	}
}

// Wheels own supported ground. A high-n.z chassis hit while two or more
// suspension points are active is a belly scrape, not a wall. Walls (n.z
// below 0.50) still enter the manifold. This does not change wheel probes
// or spring/damper coefficients.
// P2.6a: only a matching wheel support plane may own a non-penetrating
// ground contact. Never suppress genuine chassis penetration into obstacles.
function bool ChassisGroundOwnedByWheels(
	Actor Hit, vector SurfaceUU, vector HitNorm, float SeparationUU)
{
	local int i, Matches;
	local vector N;
	if (!bSuspensionEnabled || WheelContactCount < 2 || Hit == None
		|| VSize(HitNorm) < 0.5 || HitNorm.Z < 0.50)
		return False;
	N = Normal(HitNorm);
	Matches = 0;
	for (i = 0; i < WheelCount; ++i)
	{
		if (PrevWheelHadContact[i] != 1 || LastWheelHitActor[i] != Hit
			|| VSize(LastWheelNormal[i]) < 0.5)
			continue;
		if ((Normal(LastWheelNormal[i]) Dot N) < 0.98)
			continue;
		if (Abs((LastWheelHitUU[i] - SurfaceUU) Dot N) > 2.0)
			continue;
		Matches++;
	}
	// The wheel suspension already owns this coplanar floor, even during
	// a brief OBB overlap near a ramp seam. Check ownership before depth.
	if (Matches >= 2)
		return True;
	// Preserve actual chassis impacts only against unmatched planes.
	if (SeparationUU < -0.25)
		ChassisBellyPreservedCount++;
	return False;
}

// Surface point is unverified: use only actor/normal, never claim coplanarity.
function bool ChassisFallbackNormalOwnedByWheels(Actor Hit, vector HitNorm)
{
	local int i, Matches;
	local vector N;
	if (!bSuspensionEnabled || WheelContactCount < 2 || Hit == None
		|| VSize(HitNorm) < 0.5 || HitNorm.Z < 0.50)
		return False;
	N = Normal(HitNorm);
	Matches = 0;
	for (i = 0; i < WheelCount; ++i)
		if (PrevWheelHadContact[i] == 1 && LastWheelHitActor[i] == Hit
			&& VSize(LastWheelNormal[i]) > 0.5
			&& (Normal(LastWheelNormal[i]) Dot N) >= 0.98)
			Matches++;
	return (Matches >= 2);
}

// P0.6 contact path. Zero-extent HitLocation is a world surface point. A
// swept-Extent HitLocation is treated only as the proxy centre at impact and
// receives a second, zero-extent verification before it may create a lever arm.
function bool ResampleChassisSweep(
	Actor ExpectedHit, vector AtImpact, vector N,
	out vector Surface, out vector SurfaceNormal)
{
	local vector A, B, C, D, P, H, HN;
	local float Dist, Best;
	local int I;
	local Actor Hit;
	if(ExpectedHit==None)
		return False;
	class'HB2WorldQuery'.static.OBBFaceCorners(AtImpact,ChassisHalfUU,Rotation,N,A,B,C,D);
	Best=100000;
	for(I=0;I<5;I++)
	{
		if(I==0) P=A;
		else if(I==1) P=B;
		else if(I==2) P=C;
		else if(I==3) P=D;
		else P=(A+B+C+D)*0.25;
		if(!class'HB2WorldQuery'.static.GroundQuery(Self,P+N*10.0,-N,22.0,True,H,HN,Dist,Hit))
			continue;
		if(Hit!=ExpectedHit || (Normal(HN) Dot N)<0.88 || Abs(Dist-10.0)>=Best)
			continue;
		Best=Abs(Dist-10.0);
		Surface=H;
		SurfaceNormal=Normal(HN);
	}
	return Best<100000;
}

// Depth is measured along the sampled surface normal against the actual OBB
// slice. The furthest corner of an infinite support plane is not used here.
function float MeshPointDepthUU(vector Center, vector Point, vector N)
{
	local vector P, D, H;
	local float Along, HalfSize, Origin, Lo, Hi, NearT, FarT, Swap;
	local int Axis;
	P=(Point-Center) << Rotation;
	D=N << Rotation;
	H=ChassisHalfUU;
	NearT=-100000.0;
	FarT=100000.0;
	for(Axis=0;Axis<3;Axis++)
	{
		if(Axis==0){Origin=P.X; Along=D.X; HalfSize=H.X;}
		else if(Axis==1){Origin=P.Y; Along=D.Y; HalfSize=H.Y;}
		else {Origin=P.Z; Along=D.Z; HalfSize=H.Z;}
		if(Abs(Along)<0.0001)
		{
			if(Abs(Origin)>HalfSize) return 0.0;
			continue;
		}
		Lo=(-HalfSize-Origin)/Along;
		Hi=(HalfSize-Origin)/Along;
		if(Lo>Hi){Swap=Lo; Lo=Hi; Hi=Swap;}
		NearT=FMax(NearT,Lo);
		FarT=FMin(FarT,Hi);
		if(NearT>FarT) return 0.0;
	}
	// Clip against lower nose/tail chamfers measured from all 1545 Bulldog mesh vertices.
    // These limits enclose the rendered mesh with a small margin; the legacy cube is unchanged.
    if(ChassisProfile=="p15_vehicle")
    {
        for(Axis=0;Axis<6;Axis++)
        {
            if(Axis<3){Origin=P.X; Along=D.X;}else{Origin=-P.X; Along=-D.X;}
            if(Axis%3==0){Origin-=0.5*P.Z;Along-=0.5*D.Z;HalfSize=125.0;}
            else if(Axis%3==1){Origin-=P.Z;Along-=D.Z;HalfSize=139.0;if(Axis>=3)HalfSize=134.0;}
            else{Origin-=2.0*P.Z;Along-=2.0*D.Z;HalfSize=172.0;if(Axis>=3)HalfSize=157.0;}
            if(Abs(Along)<0.0001){if(Origin>HalfSize)return 0.0;continue;}
            Hi=(HalfSize-Origin)/Along;
            if(Along>0.0)FarT=FMin(FarT,Hi);else NearT=FMax(NearT,Hi);
            if(NearT>FarT)return 0.0;
        }
    }
    // A small allowance handles a point just through the top of the OBB
	// after a fast drop. Distant terrain above the body is not support.
	if(FarT < -6.0) return 0.0;
	return FMax(0.0,-NearT);
}

function bool V9ClipPlane(vector P, vector D, vector PlaneN, float Bound, out float NearT, out float FarT)
{
    local float A,B,T;
    A=D Dot PlaneN; B=Bound-(P Dot PlaneN);
    if(Abs(A)<0.0001) return B>=0;
    T=B/A;
    if(A>0) FarT=FMin(FarT,T); else NearT=FMax(NearT,T);
    return NearT<=FarT;
}
// Three overlapping lower convex sections. Support constants measured from
// all clipped triangles of the original Bulldog vertex mesh, margin 1.5 UU.
// Upper and lateral limits intentionally retain the legacy physics proxy.
function float V9CompoundDepthUU(vector Center, vector Point, vector N)
{
    local vector P,D;
    local float NearT,FarT,Lo,Hi,Best;
    local int Part,K; local float Entry[3],ExitT[3]; local int Valid[3]; local bool Inside;
    P=(Point-Center) << Rotation;
    D=N << Rotation;
    for(Part=0;Part<3;Part++)
    {
        if(Part==0){Lo=-118;Hi=-55;}
        else if(Part==1){Lo=-65;Hi=45;}
        else{Lo=35;Hi=118;}
        NearT=-100000; FarT=100000;
        if(!V9ClipPlane(P,D,vect(1,0,0),Hi,NearT,FarT)) continue;
        if(!V9ClipPlane(P,D,vect(-1,0,0),-Lo,NearT,FarT)) continue;
        if(!V9ClipPlane(P,D,vect(0,1,0),ChassisHalfUU.Y,NearT,FarT)) continue;
        if(!V9ClipPlane(P,D,vect(0,-1,0),ChassisHalfUU.Y,NearT,FarT)) continue;
        if(!V9ClipPlane(P,D,vect(0,0,1),ChassisHalfUU.Z,NearT,FarT)) continue;
        if(!V9ClipPlane(P,D,vect(0,0,-1),ChassisHalfUU.Z,NearT,FarT)) continue;
        if(Part==0)
        {
            if(!V9ClipPlane(P,D,vect(-1,-1,-1),182,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,0,-1),134,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,1,-1),182,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,-1,-1),85,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,0,-1),32,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,1,-1),85,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,-1,-1),16,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,0,-1),-31,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,1,-1),16,NearT,FarT)) continue;
        }
        else if(Part==1)
        {
            if(!V9ClipPlane(P,D,vect(-1,-1,-1),144,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,0,-1),94,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,1,-1),144,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,-1,-1),89,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,0,-1),29,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,1,-1),89,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,-1,-1),112,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,0,-1),65,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,1,-1),112,NearT,FarT)) continue;
        }
        else
        {
            if(!V9ClipPlane(P,D,vect(-1,-1,-1),33,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,0,-1),-10,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(-1,1,-1),33,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,-1,-1),89,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,0,-1),36,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(0,1,-1),89,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,-1,-1),178,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,0,-1),139,NearT,FarT)) continue;
            if(!V9ClipPlane(P,D,vect(1,1,-1),178,NearT,FarT)) continue;
        }
        Valid[Part]=1; Entry[Part]=NearT; ExitT[Part]=FarT; if(NearT<=0 && FarT>=0){Inside=True; Best=FMax(Best,-NearT); }
    }
    if(!Inside) return 0; for(K=0;K<3;K++) for(Part=0;Part<3;Part++) if(Valid[Part]==1 && ExitT[Part]>=-Best && Entry[Part]<=0) Best=FMax(Best,-Entry[Part]); return FMax(0,Best);
}



function int AddMeshBellyContacts(vector Center, vector CentralPoint,
	vector CentralNormal, Actor ExpectedHit)
{
	local vector A,B,C,D,Mid,Sample,P,N,Down,Proxy;
	local vector Points[16], Normals[16];
	local float Depths[16], Dist, Depth, Best, SupportLoad, SkidScale;
	local int I,J,Pick,Added,BaseId,ProbeCount,Row,Col;
	local Actor Hit; local bool bCompound;

	Down=vect(0,0,-1);
    bCompound=!UsesSplitBulldog() && WheelCount==4 && ChassisProfile=="p15_vehicle" && (ExpectedHit.IsA('StaticMeshActor') || ExpectedHit.bIsStaticMesh);
    ProbeCount=9; if(bCompound) ProbeCount=16;
	Proxy=ChassisAABBProxyUU();
	class'HB2WorldQuery'.static.OBBFaceCorners(Center,ChassisHalfUU,Rotation,
		CentralNormal,A,B,C,D);
	Mid=(A+B+C+D)*0.25;
	for(I=0;I<ProbeCount;I++)
	{
		if(I==0){P=CentralPoint; N=CentralNormal;}
		else
		{
			if(bCompound)
            {
                Row=(I-1)/3; Col=I-1-3*Row; Sample.X=-100.0+Row*50.0;
                Sample.Y=(Col-1)*42.0;
                Sample.Z=-24.0;
                Sample=Center+(Sample >> Rotation);
            }
            else
            {
if(I==1) Sample=A;
			else if(I==2) Sample=B;
			else if(I==3) Sample=C;
			else if(I==4) Sample=D;
			else if(I==5) Sample=(A+B)*0.5;
			else if(I==6) Sample=(B+D)*0.5;
			else if(I==7) Sample=(D+C)*0.5;
			else Sample=(C+A)*0.5;
			Sample=Mid+(Sample-Mid)*0.88;
			}
            Sample.Z=Center.Z+Proxy.Z+8.0;
			if(!class'HB2WorldQuery'.static.GroundQuery(Self,Sample,Down,
				2.0*Proxy.Z+16.0,True,P,N,Dist,Hit))
				continue;
			if(Hit!=ExpectedHit || VSize(N)<0.5)
				continue;
			N=Normal(N);
		}
		if(N.Z<0.50 && (!ExpectedHit.IsA('TerrainInfo') || N.Z<0.05)) continue;
		if(bCompound)
            Depth=V9CompoundDepthUU(Center,P,N);
        else 
            Depth=MeshPointDepthUU(Center,P,N);
		if(Depth<0.10) continue;
		if((!ExpectedHit.IsA('TerrainInfo') || Depth<2.0) && ChassisGroundOwnedByWheels(ExpectedHit,P,N,-Depth)) continue;
		Points[I]=P;
		Normals[I]=N;
		Depths[I]=Depth;
	}
	SkidScale=1;
	if(bMeshBellySkidFriction)
	{
		for(I=0;I < WheelCount;I++) SupportLoad+=WheelLoadAt(I);
		// When the wheels carry weight, the belly rubs like a skid plate.
		// Normal impulses still prevent penetration and landings stay solid.
		SkidScale=1.0-0.82*FClamp(SupportLoad/FMax(1.0,MassKg*9.81),0.0,1.0);
	}
	BaseId=6000+ContactFeatureId(ExpectedHit,True);
	for(J=0;J<3 && ContactCount<16;J++)
	{
		Pick=-1; Best=0;
		for(I=0;I<ProbeCount;I++)
			if(Depths[I]>Best){Pick=I; Best=Depths[I];}
		if(Pick<0) break;
		P=Points[Pick];
		N=Normals[Pick];
		for(I=0;I<ProbeCount;I++)
			if(VSize(Points[I]-P)<16.0) Depths[I]=0;
		if ((ExpectedHit.IsA('StaticMeshActor') || ExpectedHit.bIsStaticMesh) && WheelContactCount>=2 && SupportLoad>MassKg*9.81*0.25 && Abs(LastGas)>0.2 && VSize(Velocity)<150 && Best<3.0 && N.Z>=0.50 && ((vect(0,0,1) >> Rotation).Z)>0.55)
            AddPointContact(P,N,Best,0.0,ExpectedHit,BaseId+Pick*10,FMin(SkidScale,0.035));
        else
            AddPointContact(P,N,Best,0.0,ExpectedHit,BaseId+Pick*10,SkidScale);
		LastSurfacePointUU=P;
		LastContactRUU=P-Center;
		LastRxNLenUU=VSize(LastContactRUU Cross N);
		Added++;
	}
	if(Added>0)
	{
		LastChassisContactMode="mesh_belly";
		LastManifoldAdded=Added;
		LastFeatureBase=BaseId;
	}
	return Added;
}


function bool VerifySupportedEdgeSweep(Actor Target, vector Prev, vector Next, vector BroadNormal, out vector P, out vector N)
{
    local vector A,B,C,D,S,H,HN,Travel;
    local Actor Hit;
    local float U,V,Dist,Best,Len;
    local int I,J;
    Travel=Next-Prev;
    Len=VSize(Travel);
    if(Len<0.001) return False;
    class'HB2WorldQuery'.static.OBBFaceCorners(Prev,ChassisHalfUU,Rotation,BroadNormal,A,B,C,D);
    Best=999999;
    for(I=0;I<3;I++) for(J=0;J<3;J++)
    {
        U=float(I)*0.5; V=float(J)*0.5;
        S=A*(1-U)*(1-V)+B*U*(1-V)+C*(1-U)*V+D*U*V;
        if(!class'HB2WorldQuery'.static.GroundQuery(Self,S-Normal(Travel)*2.0,Normal(Travel),Len+4.0,True,H,HN,Dist,Hit)) continue;
        if(Hit!=Target || VSize(HN)<0.5 || (Normal(HN) Dot Normal(Travel))>=-0.05 || Dist>=Best) continue;
        Best=Dist; P=H; N=Normal(HN);
    }
    return Best<999999;
}

function bool HasSupportedEdge(Actor Target)
{
    local int I,Count;
    if(Target==None || !bSuspensionEnabled || WheelContactCount<2) return False;
    if(Target!=Level && !Target.IsA('StaticMeshActor') && !Target.bIsStaticMesh) return False;
    for(I=0;I < WheelCount;I++)
        if(PrevWheelHadContact[I]==1 && LastWheelHitActor[I]==Target && LastWheelNormal[I].Z>0.5) Count++;
    return Count>=2;
}
function VerifyBSPCrossing(vector PrevUU,vector ProposedUU)
{
 local int I;
 local vector Offset,A,B,P,N,BestP,BestN,BestEnd,Delta;
 local Actor Hit;
 local float T,BestT,Depth;
 if(!bV101BSPGuard || ContactCount>0) return;
 Delta=ProposedUU-PrevUU;
 if(VSize(Delta)<0.5) return;
 BestT=2.0;
 for(I=0;I<9;I++)
 {
  Offset=vect(0,0,0);
  if(I<8)
  {
   Offset=ChassisHalfUU;
   if((I&1)==0) Offset.X=-Offset.X;
   if((I&2)==0) Offset.Y=-Offset.Y;
   if((I&4)==0) Offset.Z=-Offset.Z;
   Offset=Offset >> Rotation;
  }
  A=PrevUU+Offset; B=ProposedUU+Offset;
  if(!class'HB2WorldQuery'.static.SweepExtent(Self,A,B,vect(0,0,0),False,P,N,T,Hit)) continue;
  if(Hit!=Level || T<0.0001 || T>=BestT || T>=0.999 || VSize(N)<0.5) continue;
  N=Normal(N);
  if((Delta dot N)>=-0.1) continue;
  // V10a.1 targets the confirmed steep BSP wall path, not rolling floor contacts.
  if(Abs(N.Z)>=0.5) continue;
  BestT=T; BestP=P; BestN=N; BestEnd=B;
 }
 if(BestT<1.0)
 {
  Depth=FClamp((BestP-BestEnd) dot BestN,0.0,12.0);
  AddPointContact(BestP,BestN,Depth,0.0,Level,1900);
  LastChassisContactMode="bsp_swept_point";
  V101GuardHits++;
  if(V101GuardHits<=8) Log("HB2_V101_CCD hit="$BestP$" n="$BestN$" toi="$BestT$" depth="$Depth);
 }
}
function GatherContactsV2(vector PrevUU, vector ProposedUU)
{
	local vector HitLoc, HitNorm, Extent, Start, End, Down;
	local vector ContactPoint, SurfaceNorm;
	local vector GroundPoint, GroundNorm;
	local Actor Hit, GroundHit;
	local float PenUU, HitTime, SupportUU, SeparationUU, OffsetUU, ContactRestitution;
	local bool bHit, bGroundAdded, bReliablePoint, bDuplicate;
	local int Added;
	local vector ProxyAABB;

	Core.NativeClearContacts();
	ContactCount = 0;
	LastChassisSkipCount = 0;
	LastMaxPenUU = 0;
	LastHitActor = None;
	LastHitKind = "None";
	LastSweepHitTime = 1.0;
	LastManifoldAdded = 0;
	LastCornerSepProposed = "";
	LastCornerSepToi = "";
	LastProposedUU = ProposedUU;
	LastToiUU = ProposedUU;
	ProxyAABB = ChassisAABBProxyUU();
	Extent = ProxyAABB;

	// Sweep first. A vertical probe at the *end* of a 1/60 step can steal the
	// wall manifold after the AABB TOI and sample corners in a tunneled pose
	// (P1.3c: 2000 UU/s face_1, |???????????| 0???????????????????13.53, fid=101). Contacts belong at TOI.
	bHit = class'HB2WorldQuery'.static.SweepExtent(
		Self, PrevUU, ProposedUU, Extent, True,
		HitLoc, HitNorm, HitTime, Hit);
	if (bHit && HitTime < 0.999 && VSize(HitNorm) > 0.5)
	{
		HitNorm = Normal(HitNorm);
		LastSweepCenterUU = HitLoc;
		LastSweepHitTime = HitTime;
		LastToiUU = PrevUU + (ProposedUU - PrevUU) * HitTime;
		bReliablePoint = class'HB2WorldQuery'.static.ResolveSweepSurfacePoint(
			Self, Hit, HitLoc, HitNorm, Extent, True,
			ContactPoint, SurfaceNorm, OffsetUU);
		if (!bReliablePoint && bResampleChassisSweep)
		{
			bReliablePoint=ResampleChassisSweep(Hit,LastToiUU,HitNorm,ContactPoint,SurfaceNorm);
			if(bReliablePoint)
				OffsetUU=Abs((HitLoc-ContactPoint) Dot HitNorm);
		}
		if (bReliablePoint)
		{
			HitNorm = Normal(SurfaceNorm);
			LastSurfacePointUU = ContactPoint;
			SupportUU = class'HB2WorldQuery'.static.OBBSupportRadius(ChassisHalfUU, Rotation, HitNorm);
			SeparationUU = ((ProposedUU - LastSurfacePointUU) Dot HitNorm) - SupportUU;
			if (bSuspensionEnabled && SeparationUU > 0.5)
			{
				ChassisAABBRejectCount++;
			}
			else if (ChassisGroundOwnedByWheels(
				Hit, LastSurfacePointUU, HitNorm, SeparationUU))
			{
				LastChassisSkipCount++;
			}
			else
			{
			if (Abs(HitNorm.Z) < 0.55)
				ContactRestitution = 0.0;
			else
				ContactRestitution = Restitution;
			if (HitNorm.Z>=0.50 && (Hit.IsA('TerrainInfo') || (ChassisProfile=="p15_vehicle" && (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh))))
                Added=AddMeshBellyContacts(ProposedUU,LastSurfacePointUU,HitNorm,Hit);
            else
                Added = AddVerifiedPlaneContacts(ProposedUU, LastSurfacePointUU, HitNorm, ContactRestitution, Hit, False);
			if (Added == 0)
				ChassisFootprintRejectCount++;
			else
			{
			LastCornerSepProposed = CornerSepList(ProposedUU, LastSurfacePointUU, HitNorm);
			LastCornerSepToi = CornerSepList(LastToiUU, LastSurfacePointUU, HitNorm);
			ReliablePointContactCount += Added;
			ReliableSweepPointCount++;
			LastReliableSweepHitKind = ClassifyHit(Hit);
			LastSweepPointOffsetUU = OffsetUU;
			GroundHit = Hit;
			GroundPoint = LastApplyPointUU;
			GroundNorm = HitNorm;
			bGroundAdded = True;
			if (!bLoggedExtentSemantics)
			{
				bLoggedExtentSemantics = True;
				Log("HB2_TRACE EXTENT_CENTER_VERIFIED center="$HitLoc$" surface="$LastSurfacePointUU$" apply="$LastApplyPointUU$" normal="$HitNorm$" centerToSurfaceUU="$OffsetUU$" obbSupportUU="$SupportUU$" rXnUU="$LastRxNLenUU$" mode="$LastChassisContactMode$" added="$Added);
			}
			}
			}
		}
		else
		{
			// Diagnostic fallback: normal impulse at COM, zero penetration and no
			// invented moment arm. This geometry path remains NOT_IMPLEMENTED.
			if (Hit.IsA('TerrainInfo') && !TerrainInfo(Hit).bIsCeiling)
            {
                Start=ProposedUU+vect(0,0,1)*(ProxyAABB.Z+8.0);
                if (class'HB2WorldQuery'.static.GroundQuery(Self,Start,vect(0,0,-1),2.0*ProxyAABB.Z+16.0,True,ContactPoint,SurfaceNorm,OffsetUU,GroundHit)
                    && GroundHit==Hit && SurfaceNorm.Z>=0.05)
                {
                    Added=AddMeshBellyContacts(ProposedUU,ContactPoint,Normal(SurfaceNorm),Hit);
                    bGroundAdded=(Added>0);
                    GroundNorm=Normal(SurfaceNorm);
                }
                if (!bGroundAdded) ChassisFootprintRejectCount++;
            }
            else if (bSuspensionEnabled && WheelContactCount>0 && HitNorm.Z>=0.34
                && (Hit==Level || Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh))
            {
                // A ground-like broadphase normal is not a contact point.
                // Reconstruct belly contacts on the actual finite surfaces.
                Start=ProposedUU+vect(0,0,1)*(ProxyAABB.Z+8.0);
                ContactPoint=ProposedUU+vect(0,0,1000);
                SurfaceNorm=vect(0,0,1);
                if(class'HB2WorldQuery'.static.GroundQuery(Self,Start,vect(0,0,-1),2.0*ProxyAABB.Z+16.0,True,GroundPoint,GroundNorm,OffsetUU,GroundHit)
                    && GroundHit==Hit && GroundNorm.Z>=0.34)
                {
                    ContactPoint=GroundPoint; SurfaceNorm=Normal(GroundNorm);
                }
                Added=AddMeshBellyContacts(ProposedUU,ContactPoint,SurfaceNorm,Hit);
                bGroundAdded=(Added>0);
                GroundHit=Hit; GroundNorm=SurfaceNorm;
                if(!bGroundAdded) ChassisFootprintRejectCount++;
            }
            else if (HasSupportedEdge(Hit))
            {
                if(VerifySupportedEdgeSweep(Hit,PrevUU,ProposedUU,HitNorm,ContactPoint,SurfaceNorm))
                {
                    if(!ChassisGroundOwnedByWheels(Hit,ContactPoint,SurfaceNorm,-MeshPointDepthUU(ProposedUU,ContactPoint,SurfaceNorm)))
                    {
                        PenUU=FMin(12.0,MeshPointDepthUU(ProposedUU,ContactPoint,SurfaceNorm));
                        AddPointContact(ContactPoint,SurfaceNorm,PenUU,0.0,Hit,900+ContactFeatureId(Hit,False));
                        LastChassisContactMode="edge_verified";
                        GroundHit=Hit; GroundNorm=SurfaceNorm; bGroundAdded=True;
                    }
                    else LastChassisSkipCount++;
                }
                else ChassisFootprintRejectCount++;
            }
            else if (ChassisFallbackNormalOwnedByWheels(Hit, HitNorm))
				LastChassisSkipCount++;
			else
			{
			FallbackPointContactCount++;
   if(Hit==Level)V132AuditFallback(ProposedUU,HitNorm);
			LastSurfacePointUU = HitLoc;
			LastContactRUU = vect(0,0,0);
			LastRxNLenUU = 0;
			LastChassisContactMode = "com_fallback";
			AddPointContact(ProposedUU, HitNorm, 0.0, 0.0, Hit,
				900 + ContactFeatureId(Hit, False));
			GroundHit = Hit;
			GroundNorm = HitNorm;
			bGroundAdded = True;
			if (FallbackPointContactCount <= 4)
				Log("HB2_TRACE NOT_IMPLEMENTED sweep contact point fallback=COM hit="$Hit$" kind="$ClassifyHit(Hit)$" center="$HitLoc$" normal="$HitNorm);
			}
		}
	}

	// Vertical support probe. Skip if the sweep already owns this surface.
	Start = ProposedUU + vect(0,0,1) * (ProxyAABB.Z + 8);
	End = ProposedUU - vect(0,0,1) * (ProxyAABB.Z + 400);
	Down = vect(0,0,-1);
	bHit = class'HB2WorldQuery'.static.GroundQuery(
		Self, Start, Down, VSize(End - Start), True,
		HitLoc, HitNorm, OffsetUU, Hit);
	if (bHit && VSize(HitNorm) > 0.5 && HitNorm.Z >= 0.34)
	{
		HitNorm = Normal(HitNorm);
		bDuplicate = bGroundAdded && Hit == GroundHit
			&& ((HitNorm Dot GroundNorm) > 0.98 || (LastChassisContactMode=="mesh_belly" && (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh)));
		if (bDuplicate)
		{
			DuplicateContactCount++;
		}
		else
		{
			SupportUU = class'HB2WorldQuery'.static.OBBSupportRadius(ChassisHalfUU, Rotation, HitNorm);
			SeparationUU = ((ProposedUU - HitLoc) Dot HitNorm) - SupportUU;
			if ((!bSuspensionEnabled && SeparationUU <= 4.0)
				|| (bSuspensionEnabled && SeparationUU < 0.0))
			{
				if (ChassisGroundOwnedByWheels(Hit, HitLoc, HitNorm, SeparationUU))
					LastChassisSkipCount++;
				else if (Hit.IsA('TerrainInfo') || (Hit==Level && bSuspensionEnabled && WheelContactCount>0) || (bSampleMeshBelly && (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh)))
					Added=AddMeshBellyContacts(ProposedUU,HitLoc,HitNorm,Hit);
				else if (HitNorm.Z >= 0.90
					&& !(bVerifyMeshFootprints && (Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh)))
				{
					PenUU = FMax(0.0, -SeparationUU);
					ContactPoint = class'HB2WorldQuery'.static.ProjectOnPlane(ProposedUU, HitLoc, HitNorm);
					if(bV111LocalBSPDepth && bSuspensionEnabled && Hit==Level)
                    PenUU=V111PlaneDepth(ProposedUU,ContactPoint,HitNorm,PenUU);
                LastSurfacePointUU = HitLoc;
					LastContactRUU = ContactPoint - ProposedUU;
					LastRxNLenUU = VSize(LastContactRUU Cross HitNorm);
					LastChassisContactMode = "plane_com";
					if(!(bV111LocalBSPDepth && bSuspensionEnabled && Hit==Level) || PenUU>0.01)
                    {
                    AddPointContact(ContactPoint, HitNorm, PenUU, 0.0, Hit,
						ContactFeatureId(Hit, True));
					Added = 1;
					LastManifoldAdded = 1;
					LastFeatureBase = ContactFeatureId(Hit, True);
                    }
				}
				else
					Added = AddVerifiedPlaneContacts(ProposedUU, HitLoc, HitNorm, 0.0, Hit, True);
				ReliablePointContactCount += Added;
				if (!bLoggedLineSemantics)
				{
					bLoggedLineSemantics = True;
					Log("HB2_TRACE LINE_SURFACE verified mode="$LastChassisContactMode$" apply="$LastApplyPointUU$" normal="$HitNorm$" separationUU="$SeparationUU$" obbSupportUU="$SupportUU$" rXnUU="$LastRxNLenUU$" added="$Added);
				}
			}
		}
	}
	// Native Core3D consumes obstacle contacts in the same fixed substep
	// as the suspension and chassis, without changing the tyre force model.
	if(!V171Enabled())GatherWheelObstacleContacts(ProposedUU);
 if(LastSweepHitTime<0.999 || WheelContactCount<WheelCount) VerifyBSPCrossing(PrevUU,ProposedUU);
}


// P2.6b: conservative front-of-tire obstacle feelers.
// UE227 does not expose a swept wheel sphere. Seven finite radial rays sample
// the front hemisphere of the tyre; eligible StaticMesh hits yield one physical
// chassis impulse contact at the wheel surface, separate from tyre traction.
// This is *not* a replacement for a native sphere/convex wheel narrowphase.
function GatherWheelObstacleContacts(vector ProposedUU)
{
	local vector Fwd, Right, Up, Travel, Axle, Down, AttachUU, WheelCenter, WheelVelM, PlanarWheelVel;
	local vector Dir, HitLoc, HitNorm, BestPoint, BestNorm, ContactM, SurfaceVelM;
	local vector FaceProbe, FacePoint, FaceNormal;
	local Actor FaceActor;
	local float FaceDistance;
	local float RadiusUU, LengthUU, DistUU, PenUU, BestPenUU;
	local float SteerRad, Cs, Ss, ObstacleMu;
	local Actor Hit, BestHit;
	local int i, p, BestProbe;

	WheelObstacleContactCount = 0;
	WheelObstacleLastWheel = -1;
	WheelObstacleLastPenUU = 0;
	WheelObstacleLastActor = None;
	WheelObstacleLastNormal = vect(0,0,0);
	WheelObstacleLastPointUU = vect(0,0,0);
	if (!bWheelObstacleContactsEnabled || !bSuspensionEnabled
		|| ChassisProfile != "p15_vehicle" || Core == None)
		return;
	GetAxes(Rotation, Fwd, Right, Up);
	for (i = 0; i < WheelCount; ++i)
	{
		SteerRad = 0;
		if (i < 2)
			SteerRad = V14WheelSteer(i,EffectiveSteerRad());
		Cs = Cos(SteerRad);
		Ss = Sin(SteerRad);
		Travel = Fwd * Cs + Right * Ss;
		Axle = Right * Cs - Fwd * Ss;
		Down = Normal(SuspensionAxisBody[i] >> Rotation);
		AttachUU = ProposedUU + (SuspensionAttachmentUU[i] >> Rotation);
		LengthUU = LastWheelLengthUU[i];
		if (LengthUU < 0.5 && PrevWheelHadContact[i] == 0)
			LengthUU = SuspensionRestUU[i];
		WheelCenter = AttachUU + Down * LengthUU;
		// When moving, probe the tyre's actual direction of travel, not
		// the throttle command. Covers rollback and sideways sliding.
		// At very low speed retain the steered/commanded front hemisphere.
		WheelVelM = PointVelocityMps(
			class'HB2WorldQuery'.static.UUToMVec(WheelCenter));
		PlanarWheelVel = WheelVelM - Up * (WheelVelM Dot Up);
		if (VSize(PlanarWheelVel) >= 0.50)
		{
			Travel = Normal(PlanarWheelVel);
			Axle = Normal(Up Cross Travel);
		}
		else if (LastGas < -0.05)
			Travel = -Travel;
		RadiusUU = WheelRadiusUU[i];
		BestPenUU = 0.0;
		BestHit = None;
		BestProbe = -1;
		for (p = 0; p < 7; ++p)
		{
			if (p == 0)
				Dir = Travel;
			else if (p == 1)
				Dir = Normal(Travel + Down * 0.45);
			else if (p == 2)
				Dir = Normal(Travel + Down * 0.75);
			else if (p == 3)
				Dir = Normal(Travel - Down * 0.35);
			else if (p == 4)
				Dir = Normal(Travel - Down * 0.65);
			else if (p == 5)
				Dir = Normal(Travel + Axle * 0.40);
			else
				Dir = Normal(Travel - Axle * 0.40);
			if (!class'HB2WorldQuery'.static.GroundQuery(
				Self, WheelCenter, Dir, RadiusUU, True,
				HitLoc, HitNorm, DistUU, Hit))
				continue;
			if (Hit == None || !(Hit.IsA('StaticMeshActor') || Hit.bIsStaticMesh || (bV112BSPWheelObstacle && Hit==Level)))
				continue;
			if (VSize(HitNorm) < 0.5 || DistUU < 0.1)
				continue;
			HitNorm = Normal(HitNorm);
			// Upward-facing ground is handled by suspension tyre rays.
			// Obstacle surfaces must genuinely oppose wheel travel.
			if ((HitNorm Dot Travel) > -0.15 || HitNorm.Z > 0.90 || (Hit==Level && Abs(HitNorm.Z)>0.35))
				continue;
			if ((HitNorm Dot Normal(WheelCenter - HitLoc)) < 0.40)
				continue;
			// Verify the face above the sample so a short mesh seam or
			// bevel cannot repeatedly contribute an obstacle impulse.
			FaceProbe = HitLoc + vect(0,0,1) * (RadiusUU * 0.45);
			if (!class'HB2WorldQuery'.static.GroundQuery(Self, FaceProbe + HitNorm * 3.0,
				-HitNorm, 6.0, True, FacePoint, FaceNormal, FaceDistance, FaceActor)
				|| FaceActor != Hit || (Normal(FaceNormal) Dot HitNorm) < 0.92)
				continue;
			// Prevent a second solver contact on the same supported plane.
			if (LastWheelHitActor[i] == Hit
				&& VSize(LastWheelNormal[i]) > 0.5
				&& (HitNorm Dot Normal(LastWheelNormal[i])) > 0.98
				&& Abs((LastWheelHitUU[i] - HitLoc) Dot HitNorm) <= 2.0)
				continue;
			PenUU = RadiusUU - DistUU;
            if(Hit==Level)
            {
                // Normal depth of the radial sample, not the ray length.
                PenUU=FMin(6.0,PenUU*FMax(0.0,HitNorm Dot Normal(WheelCenter-HitLoc)));
            }
			if (PenUU <= 0.10)
				continue;
			WheelObstacleProbeHitTotal++;
			if (PenUU > BestPenUU)
			{
				BestPenUU = PenUU;
				BestPoint = HitLoc;
				BestNorm = HitNorm;
				BestHit = Hit;
				BestProbe = p;
			}
		}
		if (BestProbe < 0)
			continue;
		// The native solver currently accepts up to 16 world contacts.
		// Avoid exceeding it when chassis has a multi-point manifold.
		if (ContactCount + WheelObstacleContactCount >= 16)
			break;
		ContactM = class'HB2WorldQuery'.static.UUToMVec(BestPoint);
		SurfaceVelM = ContactSurfaceVelocityMps(BestHit,BestPoint);
        ObstacleMu=FClamp(TireMu,0.0,1.0);
        if(BestHit==Level){ObstacleMu=0.15;V112WallContacts++;}
		Core.NativeAddContactAtPoint(
			ContactM.X, ContactM.Y, ContactM.Z,
			BestNorm.X, BestNorm.Y, BestNorm.Z,
			class'HB2WorldQuery'.static.UUToM(BestPenUU),
			0.0, ObstacleMu,
			SurfaceVelM.X, SurfaceVelM.Y, SurfaceVelM.Z,
			4000 + i * 100 + ContactFeatureId(BestHit, False));
		if(bV158Sample)V158Contact(BestPoint,BestNorm,BestPenUU,BestHit,4000+i*100+ContactFeatureId(BestHit,False),ObstacleMu);
 WheelObstacleContactCount++;
		WheelObstacleContactTotal++;
		if (bDiagnosticLog && Level.TimeSeconds >= NextWheelObstacleEventLogTime)
		{
			NextWheelObstacleEventLogTime = Level.TimeSeconds + 0.25;
			Log("HB2_P26B HIT t="$Level.TimeSeconds
				$" wheel="$i$" probe="$BestProbe$" actor="$BestHit
				$" loc="$BestPoint$" n="$BestNorm
				$" penUU="$BestPenUU$" chassisN="$ContactCount
				$" chassisPoint="$LastContactPointUU$" gas="$LastGas
				$" chassisHalf="$ChassisHalfUU);
		}
		if (BestPenUU > WheelObstacleLastPenUU)
		{
			WheelObstacleLastPenUU = BestPenUU;
			WheelObstacleLastWheel = i;
			WheelObstacleLastActor = BestHit;
			WheelObstacleLastPointUU = BestPoint;
			WheelObstacleLastNormal = BestNorm;
		}
	}
}

function float WheelStatusAt(int i)
{
	if (i == 0) return Core.OutWheel0Status;
	if (i == 1) return Core.OutWheel1Status;
	if (i == 2) return Core.OutWheel2Status;
	if (i == 3) return Core.OutWheel3Status;
 if (i == 4) return Core.OutWheel4Status;
 return Core.OutWheel5Status;
}

function float WheelLoadAt(int i)
{
	if (i == 0) return Core.OutWheel0NormalLoad_N;
	if (i == 1) return Core.OutWheel1NormalLoad_N;
	if (i == 2) return Core.OutWheel2NormalLoad_N;
	if (i == 3) return Core.OutWheel3NormalLoad_N;
 if (i == 4) return Core.OutWheel4NormalLoad_N;
 return Core.OutWheel5NormalLoad_N;
}

function bool WheelTireActive(int i)
{
	if (!bSuspensionEnabled)
		return False;
	if (i < 0 || i >= WheelCount)
		return False;
	if (VSize(LastWheelNormal[i]) < 0.5)
		return False;
	if (WheelStatusAt(i) < 2.5)
		return False;
	if (WheelLoadAt(i) <= 0)
		return False;
	return True;
}

function vector PointVelocityMps(vector PointM)
{
	local vector Com, R, Omega, Vel;
	Com.X = Core.OutPosX_m;
	Com.Y = Core.OutPosY_m;
	Com.Z = Core.OutPosZ_m;
	Omega.X = Core.OutAngX_radps;
	Omega.Y = Core.OutAngY_radps;
	Omega.Z = Core.OutAngZ_radps;
	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	R = PointM - Com;
	return Vel + (Omega Cross R);
}

function vector SteerLongDir(vector Fwd, vector Nrm, float SteerRad)
{
	local vector LongDir, Lat;
	LongDir = Fwd - Nrm * (Fwd Dot Nrm);
	if (VSize(LongDir) < 0.05)
		return vect(0,0,0);
	LongDir = Normal(LongDir);
	if (Abs(SteerRad) < 0.001)
		return LongDir;
	Lat = Nrm Cross LongDir;
	if (VSize(Lat) < 0.05)
		return LongDir;
	Lat = Normal(Lat);
	return Normal(LongDir * Cos(SteerRad) + Lat * Sin(SteerRad));
}

function float V179RoadLimit()
{
    if(WheelCount==6)return FMin(MaxRoadSpeedMps,7.777778);
    return FMin(MaxRoadSpeedMps,8.888889);
}
function float V184SteerSupportFactor(float Speed)
{
 local int I;
 local float MinNZ,MinLoad,SumLoad,L,R,Transfer,Support;
 if(WheelContactCount!=WheelCount || ContactCount>0 || WheelCount<4)return 0;
 MinNZ=1;MinLoad=1000000000;
 for(I=0;I<WheelCount;I++){
  if(PrevWheelHadContact[I]!=1)return 0;
  MinNZ=FMin(MinNZ,LastWheelNormal[I].Z);
  Support=WheelLoadAt(I);
  MinLoad=FMin(MinLoad,Support);SumLoad+=Support;
  if((I&1)==0)L+=Support;else R+=Support;
 }
 if(SumLoad<MassKg*6.0)return 0;
 Transfer=Abs(L-R)/FMax(1,SumLoad);
 return FClamp((Abs(Speed)-4.5)/2.0,0,1)
  *FClamp((MinNZ-0.98)/0.015,0,1)
  *FClamp((0.16-Abs(Core.OutPitch_rad))/0.10,0,1)
  *FClamp((0.16-Abs(Core.OutRoll_rad))/0.10,0,1)
  *FClamp((0.65-Transfer)/0.15,0,1)
  *FClamp((MinLoad*WheelCount/SumLoad-0.08)/0.12,0,1);
}
function bool V185Enabled()
{ return V171Enabled() && HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bV185Steer; }
function float V185TargetSupport()
{
 local int I,Count;
 local float SumLoad,L,R,MinDot,Load,Transfer;
 local vector Avg,N;
 if(ContactCount>0 || LastMaxPenUU>2.0 || WheelCount<4)return 0;
 for(I=0;I<WheelCount;I++)
 {
  Load=FMax(0,WheelLoadAt(I));SumLoad+=Load;
  if((I&1)==0)L+=Load;else R+=Load;
  if(PrevWheelHadContact[I]==1 && VSize(LastWheelNormal[I])>0.5){Count++;Avg+=Normal(LastWheelNormal[I]);}
 }
 if(Count<WheelCount-1 || SumLoad<MassKg*5.5 || VSize(Avg)<1)return 0;
 Avg=Normal(Avg);MinDot=1;
 for(I=0;I<WheelCount;I++)if(PrevWheelHadContact[I]==1 && VSize(LastWheelNormal[I])>0.5)
 {N=Normal(LastWheelNormal[I]);MinDot=FMin(MinDot,N Dot Avg);}
 Transfer=Abs(L-R)/FMax(1,SumLoad);
 return FClamp((float(Count)/float(WheelCount)-0.65)/0.35,0,1)
  *FClamp((MinDot-0.94)/0.045,0,1)
  *FClamp((Avg.Z-0.80)/0.17,0,1)
  *FClamp((0.25-Abs(Core.OutPitch_rad))/0.13,0,1)
  *FClamp((0.22-Abs(Core.OutRoll_rad))/0.12,0,1)
  *FClamp((0.72-Transfer)/0.20,0,1);
}
function float ModernSteerLimitRad(float Speed)
{
	local float WheelbaseM, CornerAccel, TanMax, AccelRatio, Gain,LockAngle;
	if (MaxCorneringAccelMps2 <= 0.0)
		return MaxSteerRad;
	WheelbaseM = class'HB2WorldQuery'.static.UUToM(
		Abs(SuspensionAttachmentUU[0].X - SuspensionAttachmentUU[2].X));
	if (WheelbaseM <= 0.01)
		return MaxSteerRad;
 if(V171Enabled() && Core!=None)
 {
  if(WheelCount==6)WheelbaseM=class'HB2WorldQuery'.static.UUToM(Abs(SuspensionAttachmentUU[0].X-0.5*(SuspensionAttachmentUU[2].X+SuspensionAttachmentUU[4].X)));
  LockAngle=MaxSteerRad+0.12*FClamp((3.5-Abs(Speed))/3.0,0,1);
  // Native C curvature envelope, independent of engine torque.
  CornerAccel=HB2TestGame(Level.Game).V184CornerAccel; if(HB2TestGame(Level.Game).bV184Adaptive)CornerAccel=2.7+(CornerAccel-2.7)*V184SteerSupportFactor(Speed);
  if(V185Enabled()) {CornerAccel=2.7+(4.2-2.7)*V185Support;if(WheelCount==6)CornerAccel=2.7+(3.8-2.7)*V185Support;if(!HB2TestGame(Level.Game).bV187Adaptive || WheelCount==6)CornerAccel+=HB2TestGame(Level.Game).V187CornerBoost*V185Support;}
  return Core.NativeV125Steer(Speed,WheelbaseM,LockAngle,CornerAccel,CornerAccel,1.0);
 }
	 if(bV137Steer && Core!=None && ModernVehicleProfileActive())
 {
  Gain=1.06;if(WheelCount==4)Gain=1.03;
  return Core.NativeV125Steer(Speed,WheelbaseM,MaxSteerRad,MaxCorneringAccelMps2,HighSpeedCorneringAccelMps2,Gain);
 }
 if(bV125SteerEnvelope && Core!=None && ModernVehicleProfileActive())
 {
  Gain=1.25;if(WheelCount==6)Gain=1.12;
  return Core.NativeV125Steer(Speed,WheelbaseM,MaxSteerRad,MaxCorneringAccelMps2,HighSpeedCorneringAccelMps2,Gain);
 }
 CornerAccel = MaxCorneringAccelMps2;
	if (HighSpeedCorneringAccelMps2 > CornerAccel)
		CornerAccel += (HighSpeedCorneringAccelMps2 - CornerAccel)
			* FClamp((Speed * 3.6 - 25.0) / 19.0, 0.0, 1.0);
	LockAngle=MaxSteerRad;
 if(bV144LowLock && ModernVehicleProfileActive())LockAngle+=0.16*FClamp((4.5-Abs(Speed))/3.0,0,1);
 TanMax = Sin(LockAngle) / Cos(LockAngle);
	AccelRatio = Speed*Speed * TanMax / (CornerAccel * WheelbaseM);
	return Atan(TanMax / Sqrt(1.0 + AccelRatio*AccelRatio));
}

simulated function float V14WheelSteer(int I,float Center)
{
 local float Base,Lateral,T,Den;
 if(!bV14Ackermann || ChassisProfile!="p15_vehicle" || I>=2)return Center;
 Base=Abs(SuspensionAttachmentUU[0].X-SuspensionAttachmentUU[2].X);
 if(WheelCount==6)Base=Abs(SuspensionAttachmentUU[0].X-0.5*(SuspensionAttachmentUU[2].X+SuspensionAttachmentUU[4].X));
 Lateral=SuspensionAttachmentUU[I].Y;
 if(Base<=0.01)return Center;
 if(Core!=None)return Core.V14Ack(Center,Base,Lateral,0.65);
 T=Sin(Center)/Cos(Center);
 Den=FClamp(1-Lateral*T/Base,0.2,2);
 return Center+0.65*(Atan(T/Den)-Center);
}
simulated function float EffectiveSteerRad()
{
 if(Role!=ROLE_Authority)return NetRenderedSteer;
 if(bV143Steering)return V143AppliedSteer;
 return V143TargetSteer();
}
function V143UpdateSteering(float DT)
{
 local float Target,Rate,Speed,Limit;
 if(!bV143Steering)return;
 if(V185Enabled()){Target=V185TargetSupport();if(Target<=0)V185Support=0;else V185Support+=FClamp(Target-V185Support,-8*DT,4*DT);}
 Target=V143TargetSteer();
 Speed=Sqrt(Core.OutVelX_mps*Core.OutVelX_mps+Core.OutVelY_mps*Core.OutVelY_mps);
 Rate=2.8;if(WheelCount==4)Rate+=5.0*FClamp((Speed-2.0)/5.0,0,1);
 if(Abs(Target)<Abs(V143AppliedSteer)||Target*V143AppliedSteer<0)Rate=FMax(4.2,Rate);
 V143AppliedSteer+=FClamp(Target-V143AppliedSteer,-Rate*DT,Rate*DT);
 // Always obey the current speed safety envelope.
 if(Core!=None && ModernVehicleProfileActive())
 {
  Speed=Sqrt(Core.OutVelX_mps*Core.OutVelX_mps+Core.OutVelY_mps*Core.OutVelY_mps);
  Limit=ModernSteerLimitRad(Speed);
  V143AppliedSteer=FClamp(V143AppliedSteer,-Limit,Limit);
 }
}
simulated function float V143TargetSteer()
{
	local vector Vel, Fwd, Right, Up;
	local float Demand, Want, Speed, WheelbaseM, Limit;
	if(Role!=ROLE_Authority)return NetRenderedSteer;
 Demand = FClamp(LastSteer, -1.0, 1.0);
	Want = Demand * MaxSteerRad;
	if (Core == None || Abs(Want) < 0.001 || MaxCorneringAccelMps2 <= 0)
		return Want;
	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	if (ModernVehicleProfileActive())
	{
		// Scale steering input after limiting the full-lock angle. Partial
		// input must retain its range as the speed envelope narrows.
		Speed = Sqrt(Vel.X*Vel.X + Vel.Y*Vel.Y);
		return Demand * ModernSteerLimitRad(Speed);
	}
	GetAxes(Rotation, Fwd, Right, Up);
	Speed = Abs(Vel Dot Fwd);
	if (Speed < 0.50)
		return Want;
	WheelbaseM = class'HB2WorldQuery'.static.UUToM(
		Abs(SuspensionAttachmentUU[0].X - SuspensionAttachmentUU[2].X));
	Limit = Atan(MaxCorneringAccelMps2 * WheelbaseM / (Speed * Speed));
	return FClamp(Want, -Limit, Limit);
}

function float TireSlipAngleRad(float VLong, float VLat)
{
	if (Abs(VLong) < 0.05 && Abs(VLat) < 0.0001)
		return 0;
	if (ModernVehicleProfileActive())
		return Atan(VLat / Sqrt(VLong*VLong + 2.25));
	return Atan(VLat / FMax(Abs(VLong), 0.05));
}

function vector InverseInertiaWorldMul(vector V)
{
	local vector X, Y, Z, R;
	local float Ixx, Iyy, Izz;
	GetAxes(Rotation, X, Y, Z);
	Ixx = BoxInertiaKgM2(0);
	Iyy = BoxInertiaKgM2(1);
	Izz = BoxInertiaKgM2(2);
	if (Ixx <= 0 || Iyy <= 0 || Izz <= 0)
		return vect(0,0,0);
	R = X * ((V Dot X) / Ixx);
	R += Y * ((V Dot Y) / Iyy);
	R += Z * ((V Dot Z) / Izz);
	return R;
}

function float EffectiveMassAtPoint(vector PointM, vector Dir)
{
	local vector Com, R, RxD, Angular;
	local float K;
	if (MassKg <= 0 || Core == None || VSize(Dir) < 0.5)
		return 0;
	Dir = Normal(Dir);
	Com.X = Core.OutPosX_m;
	Com.Y = Core.OutPosY_m;
	Com.Z = Core.OutPosZ_m;
	R = PointM - Com;
	RxD = R Cross Dir;
	Angular = InverseInertiaWorldMul(RxD);
	K = 1.0 / MassKg + ((Angular Cross R) Dot Dir);
	if (K <= 0.0000001)
		return 0;
	return 1.0 / K;
}

function TrackTireForceChange(int i, float ForceMagN)
{
	local float DeltaN;
	if (i < 0 || i >= WheelCount)
		return;
	DeltaN = Abs(ForceMagN - PrevTireForceMagN[i]);
	if (DeltaN > MaxTireForceDeltaN[i])
		MaxTireForceDeltaN[i] = DeltaN;
	PrevTireForceMagN[i] = ForceMagN;
}

function TrackTireRecontact(int i, float ForceMagN)
{
	if (i < 0 || i >= WheelCount)
		return;
	if (PrevTireForceActive[i] == 0 && ForceMagN > MaxTireRecontactForceN[i])
		MaxTireRecontactForceN[i] = ForceMagN;
	PrevTireForceActive[i] = 1;
}

function ResetTireForceChangeTelemetry()
{
	local int i;
	for (i = 0; i < WheelCount; ++i)
	{
		PrevTireForceMagN[i] = Sqrt(LastTireFx[i] * LastTireFx[i]
			+ LastTireFy[i] * LastTireFy[i]);
		MaxTireForceDeltaN[i] = 0;
		MaxTireRecontactForceN[i] = 0;
		if (WheelTireActive(i))
			PrevTireForceActive[i] = 1;
		else
			PrevTireForceActive[i] = 0;
	}
}

function ClearTireTelemetry()
{
	local int i;
	LastTireActiveCount = 0;
	LastTireMaxMuUtil = 0;
	LastFrontTireYawNm = 0;
	LastRearTireYawNm = 0;
	for (i = 0; i < WheelCount; ++i)
	{
		LastTireN[i] = 0;
		LastTireVLong[i] = 0;
		LastTireVLat[i] = 0;
		LastTireSlipAngleRad[i] = 0;
		LastTireFx[i] = 0;
		LastTireFy[i] = 0;
		LastTireCapN[i] = 0;
		LastTireMuUtil[i] = 0;
		LastTireSource[i] = "none";
	}
}

function RefreshBodyMotionTelemetry()
{
	local vector Vel, Fwd, Right, Up;
	if (Core == None)
		return;
	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	GetAxes(Rotation, Fwd, Right, Up);
	LastBodyLateralSpeedMps = Vel Dot Right;
	LastRollRateRadps = Core.OutAngX_radps;
	LastYawRateRadps = Core.OutAngZ_radps;
}

function float DesiredDriveAccelMps2()
{
	local vector Vel, Fwd, Right, Up;
	local float Spd, Taper, Frac;
	local HB2TestGame G;
	if (Core == None)
		return DriverAccelMps2;
	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	Spd = VSize(Vel);
	// Keep the published P2.3/P2.4/P2.5a regression vehicle parameters
	// stable; apply the heavy-diesel demand curve only to manual driving
	// and the separate SpireVillage road test.
	G = HB2TestGame(Level.Game);
	if (bDieselDriveCurve && ChassisProfile == "p15_vehicle"
		&& ControlProfile == "p2_tires"
		&& (G == None || !(G.bP0 || G.bP1 || G.bP2 || G.bP21
			|| G.bP22 || G.bP23 || G.bP24 || G.bP25a || G.bP26a)))
	{
		GetAxes(Rotation, Fwd, Right, Up);
		Spd = Abs(Vel Dot Fwd);
		if (Spd <= 5.0)
			Taper = 1.0;
		else if (Spd < 12.0)
			Taper = 1.0 - 0.25 * (Spd - 5.0) / 7.0;
		else
			Taper = 0.75 * FClamp((DieselMaxSpeedMps - Spd)
				/ FMax(1.0, DieselMaxSpeedMps - 12.0), 0.0, 1.0);
		LastDesiredDriveAccelMps2 = DieselLaunchAccelMps2 * Taper;
		return LastDesiredDriveAccelMps2;
	}
	Frac = DriverAccelMinFrac;
	if (Frac < 0.05)
		Frac = 0.05;
	if (Frac > 1.0)
		Frac = 1.0;
	if (DriverAccelFadeSpeedMps <= 0.05)
		Taper = 1.0;
	else
	{
		Taper = 1.0 - (1.0 - Frac) * FClamp(Spd / DriverAccelFadeSpeedMps, 0.0, 1.0);
	}
	LastDesiredDriveAccelMps2 = DriverAccelMps2 * Taper;
	return LastDesiredDriveAccelMps2;
}

function LogTireTelemetry()
{
	local int i;
	RefreshBodyMotionTelemetry();
	for (i = 0; i < WheelCount; ++i)
		Log("HB2_TIRE t="$Level.TimeSeconds$" i="$i
			$" contact="$WheelTireActive(i)$" status="$WheelStatusAt(i)
			$" N="$LastTireN[i]$" vLong="$LastTireVLong[i]$" vLat="$LastTireVLat[i]
			$" slipRad="$LastTireSlipAngleRad[i]$" capN="$LastTireCapN[i]
			$" Fx="$LastTireFx[i]$" Fy="$LastTireFy[i]
			$" muUtil="$LastTireMuUtil[i]$" src="$LastTireSource[i]
			$" hitUU="$LastWheelHitUU[i]$" n="$LastWheelNormal[i]);
	Log("HB2_TIRE_SUM t="$Level.TimeSeconds$" control="$ControlProfile
		$" active="$LastTireActiveCount$" loadN="$LastLoadSumN
		$" wheels="$LastCoastGroundWheels$" maxMu="$LastTireMaxMuUtil
		$" Jgas="$LastThrottleImpulseNs$" Jbrake="$LastBrakeImpulseNs
		$" Jroll="$LastRollImpulseNs$" Jeng="$LastEngineImpulseNs
		$" Jaero="$LastAeroImpulseNs$" mode="$LastCoastMode
		$" gas="$LastGas$" steer="$LastSteer$" brake="$LastBrake
		$" yawCorr="$LastYawCorrectionRadps$" steerEffRad="$LastEffectiveSteerRad
		$" bodyLatMps="$LastBodyLateralSpeedMps$" rollRate="$LastRollRateRadps
		$" yawRate="$LastYawRateRadps$" omegaZ="$Core.OutAngZ_radps
		$" driveA="$LastDesiredDriveAccelMps2
		$" chassisPenUU="$LastMaxPenUU$" chassisMode="$LastChassisContactMode
		$" retarderA="$LastRetarderAccel$" retarderJ="$LastRetarderImpulseNs$" impulseFail="$LastTireImpulseFail);
}

function ApplyOneWheelTire(int i, float DT, float LoadSum, bool bUseTireSnapshot,
	vector TireComM, vector TireVelMps, vector TireOmega, float SnapshotSteer)
{
	local vector Nrm, Fwd, Right, Up, LongDir, LatDir, PointM, Vrel, J, ComM, YawTorque;
	local float N, SteerRad, VLong, VLat, Fx, Fy, Cap, Mag, Scale, Sgn, MaxF, EffMass, LongCap;
	local string Src;
	local bool bLevelRestHold;
	local float SharedLimit, RadiusM, TireK, WheelSlipMps, InvSlipMass, UpAlign;
 local float RetarderFx, BeforeRetarderFx, RetarderCap, PreviousFx, Priority; local vector ForceCap;

	LastTireSource[i] = "none";
	if (!WheelTireActive(i) || DT <= 0 || LoadSum <= 0)
		return;
	if (TireContactRiseTime > 0)
		TireContactBlend[i] = FClamp(TireContactBlend[i] + DT / TireContactRiseTime, 0.0, 1.0);
	else
		TireContactBlend[i] = 1.0;
	SharedLimit = 1.0;
	if (bUseTireSnapshot)
		SharedLimit = 0.9 / float(Max(1, LastCoastGroundWheels));
	N = WheelLoadAt(i) * TireContactBlend[i];
	LastTireN[i] = N;
	Nrm = Normal(LastWheelNormal[i]);
	GetAxes(Rotation, Fwd, Right, Up);
	SteerRad = 0;
	if (i == 0 || i == 1)
	{
		if (bUseTireSnapshot)
			SteerRad = V14WheelSteer(i,SnapshotSteer);
		else
			SteerRad = V14WheelSteer(i,EffectiveSteerRad());
		if(bUseTireSnapshot)LastEffectiveSteerRad=SnapshotSteer;else LastEffectiveSteerRad=EffectiveSteerRad();
	}
	LongDir = SteerLongDir(Fwd, Nrm, SteerRad);
	if (VSize(LongDir) < 0.05)
		return;
	LatDir = Nrm Cross LongDir;
	if (VSize(LatDir) < 0.05)
		return;
	LatDir = Normal(LatDir);
	PointM = class'HB2WorldQuery'.static.UUToMVec(LastWheelHitUU[i]);
	if (bUseTireSnapshot)
		Vrel = TireVelMps + (TireOmega Cross (PointM - TireComM));
	else
		Vrel = PointVelocityMps(PointM);
	Vrel -= ContactSurfaceVelocityMps(LastWheelHitActor[i],LastWheelHitUU[i]);
	Vrel = Vrel - Nrm * (Vrel Dot Nrm);
	VLong = Vrel Dot LongDir;
	VLat = Vrel Dot LatDir;
	LastTireVLong[i] = VLong;
	LastTireVLat[i] = VLat;
	LastTireSlipAngleRad[i] = TireSlipAngleRad(VLong, VLat);
	Fx = 0;
	if (Abs(LastGas) > 0.05)
		Fx = LastGas * DesiredDriveAccelMps2() * MassKg * (N / LoadSum);
	Sgn = 0;
	if (Abs(LastGas) <= 0.05)
	{
		// Neutral rolling resistance must keep acting below the display/rest
		// deadzone.  The effective-mass cap below prevents velocity reversal.
		if (VLong > 0.0001)
			Sgn = 1;
		else if (VLong < -0.0001)
			Sgn = -1;
	}
	else if (VLong > CoastSpeedDeadzoneMps)
		Sgn = 1;
	else if (VLong < -CoastSpeedDeadzoneMps)
		Sgn = -1;
	if (Sgn != 0)
	{
		Fx = Fx - RollingResistanceCoeff * N * Sgn;
		if (Abs(LastGas) <= 0.05)
			Fx = Fx - EngineBrakeLoadCoeff * N * Sgn;
		if (LastBrake > 0.1)
			Fx = Fx - SpaceBrakeLoadCoeff * N * LastBrake * Sgn;
	}
	if (ModernTorqueDriveActive())
	{
		if (Abs(LastGas) > 0.05)
		{
			// Powered longitudinal force comes from actual wheel-to-ground
			// speed difference. Airborne wheels have no ground hit/force.
			RadiusM = class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]);
            WheelSlipMps = WheelOmegaRadps[i]*RadiusM - VLong;
            // Load-scaled longitudinal slip stiffness with implicit relaxation.
            // Account for wheel inertia and chassis effective mass in one step.
            TireK = 8.0*N / FMax(1.5,FMax(Abs(VLong),Abs(WheelOmegaRadps[i]*RadiusM)));
            EffMass = EffectiveMassAtPoint(PointM,LongDir);
            InvSlipMass = RadiusM*RadiusM/FMax(1.0,WheelInertiaKgM2);
            if(EffMass>0.01) InvSlipMass += 1.0/EffMass;
            TireK /= 1.0 + TireK*DT*InvSlipMass;
            Fx = FClamp(WheelSlipMps*TireK,-TireMu*N,TireMu*N);
			LastDriveMaxWheelSlipMps = FMax(LastDriveMaxWheelSlipMps,
				Abs(WheelOmegaRadps[i]
				* class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]) - VLong));
		}
		else
		{
			// Disengaged clutch: bleed *residual wheel slip* against ground
			// speed without pushing the chassis forward. Preserve the
			// independent rolling/braking Fx computed above (always opposing
			// motion). Uncontacted airborne wheels still spin down through
			// bearing drag in UpdateTorque4WD.
			WheelOmegaRadps[i] += FClamp(DT * 12.0, 0.0, 1.0)
				* (VLong / FMax(0.01,
				class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i]))
				- WheelOmegaRadps[i]);
		}
	}
	Fy = -TireLateralSlipCoeff * N * LastTireSlipAngleRad[i];
 if(bV14Relaxation && ModernVehicleProfileActive())
 {
  V14Slip[i]=Core.V14Relax(V14Slip[i],LastTireSlipAngleRad[i],VLong,DT);
  Fy=-TireLateralSlipCoeff*N*V14Slip[i];
 }
 else V14Slip[i]=0;
	// At zero driver demand, a fully supported near-level vehicle may
	// settle into static tyre friction instead of slowly integrating tiny
	// per-substep contact jitter for hours. This applies contact impulses
	// through Core3D, never snaps position, velocity or wheel locations.
	// Do not engage on slopes, partial support, or deliberate movement.
	bLevelRestHold = bLevelRestHoldEnabled && LastCoastGroundWheels == 4
		&& Abs(LastGas) < 0.05 && Abs(LastSteer) < 0.05
		&& LastBrake < 0.05 && Nrm.Z > 0.990
		&& Abs(VLong) < 0.15 && Abs(VLat) < 0.15
		&& Abs(Core.OutAngZ_radps) < 0.04;
	if (bLevelRestHold)
	{
		Fx = -EffectiveMassAtPoint(PointM, LongDir) * VLong * 0.95 * SharedLimit / DT;
		Fy = -EffectiveMassAtPoint(PointM, LatDir) * VLat * 0.95 * SharedLimit / DT;
	}
	Cap = TireMu * N;
	if (Cap < 0)
		Cap = 0;
	LastTireCapN[i] = Cap;
	if (Sgn != 0 && Fx * VLong < 0 && Abs(VLong) > 0)
	{
		EffMass = EffectiveMassAtPoint(PointM, LongDir);
		MaxF = 0.99 * SharedLimit * EffMass * Abs(VLong) / DT;
        if(bV125ActiveDrive && ModernTorqueDriveActive())
        {
            PreviousFx=Fx;
            Fx=Core.NativeV125LongForce(Fx,VLong,LastGas,LastBrake,MaxF);
            if(Abs(PreviousFx)>MaxF+0.01 && Abs(Fx)>MaxF+0.01)V125DriveReleased++;
        }
        else if (Abs(Fx) > MaxF)
            Fx = -Sgn * MaxF;
	}
	if (Fy * VLat < 0 && Abs(VLat) > 0)
	{
		EffMass = EffectiveMassAtPoint(PointM, LatDir);
		MaxF = 0.99 * SharedLimit * EffMass * Abs(VLat) / DT;
		if (Abs(Fy) > MaxF)
		{
			if (VLat > 0)
				Fy = -MaxF;
			else
				Fy = MaxF;
		}
	}
	if (bLevelRestHold && Nrm.Z > 0.9999)
    {
        UpAlign=Up Dot Nrm;
        if(UpAlign>0.9)
        {
            Fx -= (Up Dot LongDir)*N/UpAlign;
            Fy -= (Up Dot LatDir)*N/UpAlign;
        }
    }
    if (i >= 2 && ModernTorqueDriveActive() && Fx * VLong > 0.0 && Cap > 0.0)
	{
		// Rear drive yields to lateral grip under power. Preserve the full
		// friction circle and let the model's braking path handle braking.
		Fy = FClamp(Fy, -Cap, Cap);
		LongCap = Sqrt(FMax(0.0, Cap*Cap - Fy*Fy));
		Fx = FClamp(Fx, -LongCap, LongCap);
	}

    // V10a: traction-limited contact retarder. Preserve lateral grip.
    if (LastRetarderAccel > 0 && N > 0 && Cap > 0
        && Abs(VLong) > 0.1 && VLong * RetarderForwardSpeed > 0)
    {
        BeforeRetarderFx=Fx;
        LongCap=Sqrt(FMax(0.0,Cap*Cap-FMin(Abs(Fy),Cap)*FMin(Abs(Fy),Cap)));
        RetarderCap=FMin(LongCap,0.99*SharedLimit*EffectiveMassAtPoint(PointM,LongDir)*Abs(VLong)/DT);
        MaxF=FMin(RetarderCap,MassKg*LastRetarderAccel*N/LoadSum);
        if(VLong>0) Fx=FMin(Fx,-MaxF);
        else Fx=FMax(Fx,MaxF);
        RetarderFx=Fx-BeforeRetarderFx;
    }
 Mag = Sqrt(Fx * Fx + Fy * Fy);
 Src = "coast";
	if (Abs(LastGas) > 0.05)
		Src = "drive";
	else if (LastBrake > 0.1)
		Src = "brake";
	if (bLevelRestHold)
		Src = "level_rest_hold";
	if (Cap > 0 && Mag > Cap)
	{
        if((bV125FrontGrip || bV144FrontGrip) && ModernTorqueDriveActive() && i<2
            && Fx*LastGas>0 && Abs(LastGas)>0.05 && LastBrake<0.1
            && Abs(RetarderFx)<0.01 && Abs(SteerRad)>0.01)
        {
            Priority=FClamp((Abs(VLong)-2.0)/4.0,0.0,1.0)*FClamp(Abs(LastSteer),0.0,1.0);
            if(bV144FrontGrip && !bV125FrontGrip)Priority*=0.35;
            ForceCap.X=Fx;ForceCap.Y=Fy;ForceCap.Z=Cap;
            ForceCap=Core.NativeV125Friction(ForceCap,Priority);
            Fx=ForceCap.X;Fy=ForceCap.Y;
            Mag=Sqrt(Fx*Fx+Fy*Fy);
            if(Priority>0.001)V125FrontPrioritized++;
        }
        else
        {
            Scale = Cap / Mag;
            Fx = Fx * Scale;
            RetarderFx=RetarderFx*Scale;
            Fy = Fy * Scale;
            Mag = Cap;
        }
		Src = "friction_circle";
	}
	if (ModernTorqueDriveActive() && Abs(LastGas) > 0.05)
	{
		// Reaction torque is only needed for a powered/engaged wheel.
		// Neutral uses passive rolling speed and cannot self-propel.
		WheelOmegaRadps[i] -= (Fx-RetarderFx)
			* class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[i])
			* DT / FMax(1.0, WheelInertiaKgM2);
	}
	if(Abs(RetarderFx)>0.01) Src="retarder";
 LastTireFx[i] = Fx;
	LastTireFy[i] = Fy;
	if (Cap > 0)
		LastTireMuUtil[i] = Mag / Cap;
	else
		LastTireMuUtil[i] = 0;
	LastTireSource[i] = Src;
	TrackTireForceChange(i, Mag);
	TrackTireRecontact(i, Mag);
	LastTireActiveCount++;
	if (LastTireMuUtil[i] > LastTireMaxMuUtil)
		LastTireMaxMuUtil = LastTireMuUtil[i];
	J = LongDir * (Fx * DT) + LatDir * (Fy * DT);
	if (VSize(J) < 0.000001)
		return;
	if (!Core.NativeApplyImpulseAtPoint(J.X, J.Y, J.Z, PointM.X, PointM.Y, PointM.Z))
	{
		LastTireImpulseFail++;
		return;
	}
	LastRetarderImpulseNs += Abs(RetarderFx)*DT;
 if (bMeasureTireYaw)
	{
		ComM = class'HB2WorldQuery'.static.UUToMVec(Location);
		YawTorque = (PointM - ComM) Cross (J / DT);
		if (i < 2)
			LastFrontTireYawNm += YawTorque.Z;
		else
			LastRearTireYawNm += YawTorque.Z;
	}
	if (Abs(LastGas) > 0.05)
		LastThrottleImpulseNs = LastThrottleImpulseNs + Abs(Fx) * DT;
	if (LastBrake > 0.1 && Sgn != 0)
		LastBrakeImpulseNs = LastBrakeImpulseNs + Abs(SpaceBrakeLoadCoeff * N * LastBrake * Sgn) * DT;
	if (Sgn != 0)
	{
		LastRollImpulseNs = LastRollImpulseNs + RollingResistanceCoeff * N * DT;
		if (Abs(LastGas) <= 0.05)
			LastEngineImpulseNs = LastEngineImpulseNs + EngineBrakeLoadCoeff * N * DT;
	}
}

function ApplyTireForces(float DT)
{
	local int i, GroundN;
	local float LoadSum, VtMag, SnapshotSteer;
	local vector Vel, Nrm, Vt, TireComM, TireVelMps, TireOmega;
 local float RoadLimit,Approach,Grade; local vector RoadDir,GroundNormal;
	local bool bUseTireSnapshot;

	ClearTireTelemetry();
	LastDriveMaxWheelSlipMps = 0;
	UpdateTorque4WD(DT);
 LastRetarderAccel=0; LastRetarderImpulseNs=0; RetarderForwardSpeed=0; V143GradeAccel=0;V143RetarderTarget=0;
	LastRollImpulseNs = 0;
	LastEngineImpulseNs = 0;
	LastBrakeImpulseNs = 0;
	LastThrottleImpulseNs = 0;
	LastLoadSumN = 0;
	LastTangentSpeedMps = 0;
	LastCoastGroundWheels = 0;
	LastCoastMode = "air";
	GroundN = 0;
	LoadSum = 0;
	Nrm = vect(0,0,0);
	for (i = 0; i < WheelCount; ++i)
	{
		if (!WheelTireActive(i))
		{
			TireContactBlend[i] = 0;
            V14Slip[i]=0;
			TrackTireForceChange(i, 0);
			PrevTireForceActive[i] = 0;
			continue;
		}
		GroundN++;
		LoadSum = LoadSum + WheelLoadAt(i);
		Nrm = Nrm + LastWheelNormal[i];
	}
	LastLoadSumN = LoadSum;
	LastCoastGroundWheels = GroundN;
	// Always refresh body motion from Core3D, including airborne frames where
	// no tire forces run ?????????????????? otherwise HB2_TIRE_SUM keeps stale bodyLat/yawRate.
	RefreshBodyMotionTelemetry();
	if (GroundN <= 0 || LoadSum <= 0)
	{
		LastCoastMode = "air";
		LastDesiredDriveAccelMps2 = DesiredDriveAccelMps2();
		return;
	}
	    if(bRetarderEnabled && ModernTorqueDriveActive())
    {
        Vel.X=Core.OutVelX_mps; Vel.Y=Core.OutVelY_mps; Vel.Z=Core.OutVelZ_mps;
        RetarderForwardSpeed=Vel Dot Vector(Rotation);
        RoadLimit=MaxRoadSpeedMps;
        if(RetarderForwardSpeed>RoadLimit+RetarderDeadbandMps)
            LastRetarderAccel=FClamp((RetarderForwardSpeed-RoadLimit-RetarderDeadbandMps)*RetarderGain,0,RetarderMaxDecelMps2);
        V143GradeAccel=0;V143RetarderTarget=LastRetarderAccel;
        if(bV143Downhill && GroundN>=2 && VSize(Nrm)>0.5)
        {
         GroundNormal=Normal(Nrm);
         RoadDir=Normal(vector(Rotation)-GroundNormal*(vector(Rotation) Dot GroundNormal));
         Grade=CoreGravityMps2 Dot RoadDir;
         if(Grade>0.15 && GroundNormal.Z>0.5 && RetarderForwardSpeed>RoadLimit-0.65)
         {
          Approach=FClamp((RetarderForwardSpeed-RoadLimit+0.65)/0.8,0,1);
          // Grade feed-forward only near the road limit, still traction-limited.
          V143GradeAccel=Grade;
          LastRetarderAccel=FClamp(LastRetarderAccel+Grade*Approach,0,RetarderMaxDecelMps2);
          V143RetarderTarget=LastRetarderAccel;
         }
        }
    }
 // All four tyres act over the same substep. Sample the same chassis
	// motion before applying any tyre impulse so index order cannot bias slip.
	bUseTireSnapshot = ModernVehicleProfileActive();
	if (bUseTireSnapshot)
	{
		TireComM = class'HB2WorldQuery'.static.UUToMVec(Location);
		TireVelMps.X = Core.OutVelX_mps;
		TireVelMps.Y = Core.OutVelY_mps;
		TireVelMps.Z = Core.OutVelZ_mps;
		TireOmega.X = Core.OutAngX_radps;
		TireOmega.Y = Core.OutAngY_radps;
		TireOmega.Z = Core.OutAngZ_radps;
		SnapshotSteer = EffectiveSteerRad();
	}
	for (i = 0; i < WheelCount; ++i)
		ApplyOneWheelTire(i, DT, LoadSum, bUseTireSnapshot,
			TireComM, TireVelMps, TireOmega, SnapshotSteer);
	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	if (VSize(Nrm) < 0.2)
		Nrm = vect(0,0,1);
	else
		Nrm = Normal(Nrm);
	Vt = Vel - Nrm * (Vel Dot Nrm);
	VtMag = VSize(Vt);
	LastTangentSpeedMps = VtMag;
	if (Abs(LastGas) > 0.05)
		LastCoastMode = "drive";
	else if (LastBrake > 0.1)
		LastCoastMode = "brake";
	else if (VtMag < CoastSpeedDeadzoneMps)
		LastCoastMode = "rest";
	else
		LastCoastMode = "coast";
}

function bool ApplyCoreImpulseNs(vector Jns)
{
	local vector PointM;
	if (Core == None || VSize(Jns) < 0.000001)
		return True;
	PointM.X = Core.OutPosX_m;
	PointM.Y = Core.OutPosY_m;
	PointM.Z = Core.OutPosZ_m;
	return Core.NativeApplyImpulseAtPoint(
		Jns.X, Jns.Y, Jns.Z, PointM.X, PointM.Y, PointM.Z);
}

// P1.4: throttle, rolling, prototype engine-brake, Space brake and aero.
// Wheel terms use current suspension hits; aero also runs in the air.
function ApplyLongitudinalForces(float DT)
{
	local vector Vel, N, Vt, J, Fwd, Right;
	local float LoadSum, Load, VtMag, VMag, FRoll, FEng, FBrake, FWant, JMag;
	local float Scale, GasAbs;
	local int i, GroundN;

	LastRollImpulseNs = 0;
	LastEngineImpulseNs = 0;
	LastBrakeImpulseNs = 0;
	LastAeroImpulseNs = 0;
	LastThrottleImpulseNs = 0;
	LastLoadSumN = 0;
	LastTangentSpeedMps = 0;
	LastCoastGroundWheels = 0;
	LastCoastMode = "none";
	if (!bCoastResistanceEnabled || Core == None || DT <= 0)
		return;

	Vel.X = Core.OutVelX_mps;
	Vel.Y = Core.OutVelY_mps;
	Vel.Z = Core.OutVelZ_mps;
	VMag = VSize(Vel);

	if (AeroDragNsp2 > 0 && VMag > CoastSpeedDeadzoneMps)
	{
		JMag = AeroDragNsp2 * VMag * VMag * DT;
		if (JMag > MassKg * VMag * 0.99)
			JMag = MassKg * VMag * 0.99;
		J = (Vel * (-1.0 / VMag)) * JMag;
		if (ApplyCoreImpulseNs(J))
			LastAeroImpulseNs = JMag;
		Vel.X = Core.OutVelX_mps;
		Vel.Y = Core.OutVelY_mps;
		Vel.Z = Core.OutVelZ_mps;
		VMag = VSize(Vel);
	}

	if (ControlProfile == "p2_tires")
	{
		ApplyTireForces(DT);
		return;
	}

	GroundN = 0;
	LoadSum = 0;
	N = vect(0,0,0);
	if (bSuspensionEnabled)
	{
		for (i = 0; i < WheelCount; ++i)
		{
			if (VSize(LastWheelNormal[i]) < 0.5)
				continue;
			if (WheelStatusAt(i) < 2.5)
				continue;
			Load = WheelLoadAt(i);
			if (Load <= 0)
				continue;
			GroundN++;
			LoadSum += Load;
			N = N + LastWheelNormal[i];
		}
	}
	LastLoadSumN = LoadSum;
	LastCoastGroundWheels = GroundN;

	GasAbs = LastGas;
	if (Abs(GasAbs) > 0.05)
	{
		Fwd.X = Cos(Core.OutYaw_rad);
		Fwd.Y = Sin(Core.OutYaw_rad);
		Fwd.Z = 0;
		if (VSize(Fwd) < 0.01)
			Fwd = vect(1,0,0);
		else
			Fwd = Normal(Fwd);
		J = Fwd * (GasAbs * DesiredDriveAccelMps2() * MassKg * DT);
		if (SteerMode == "strafe_diag")
		{
			Right.X = -Fwd.Y;
			Right.Y = Fwd.X;
			Right.Z = 0;
			J = J + Right * (LastSteer * DesiredDriveAccelMps2() * MassKg * DT);
		}
		if (ApplyCoreImpulseNs(J))
			LastThrottleImpulseNs = VSize(J);
		LastCoastMode = "drive";
		Vel.X = Core.OutVelX_mps;
		Vel.Y = Core.OutVelY_mps;
		Vel.Z = Core.OutVelZ_mps;
	}

	if (GroundN <= 0 || LoadSum <= 0)
	{
		if (LastCoastMode == "none")
			LastCoastMode = "air";
		return;
	}

	if (VSize(N) < 0.2)
		N = vect(0,0,1);
	else
		N = Normal(N);
	Vt = Vel - N * (Vel Dot N);
	VtMag = VSize(Vt);
	LastTangentSpeedMps = VtMag;
	if (VtMag < CoastSpeedDeadzoneMps)
	{
		if (LastCoastMode == "none")
			LastCoastMode = "rest";
		return;
	}

	FRoll = RollingResistanceCoeff * LoadSum;
	FEng = 0;
	if (Abs(GasAbs) <= 0.05)
		FEng = EngineBrakeLoadCoeff * LoadSum;
	FBrake = 0;
	if (LastBrake > 0.1)
		FBrake = SpaceBrakeLoadCoeff * LoadSum * LastBrake;
	FWant = FRoll + FEng + FBrake;
	if (FWant <= 0)
		return;
	JMag = FWant * DT;
	if (JMag > MassKg * VtMag * 0.99)
		JMag = MassKg * VtMag * 0.99;
	Scale = JMag / (FWant * DT);
	J = (Vt * (-1.0 / VtMag)) * JMag;
	if (!ApplyCoreImpulseNs(J))
		return;
	LastRollImpulseNs = FRoll * DT * Scale;
	LastEngineImpulseNs = FEng * DT * Scale;
	LastBrakeImpulseNs = FBrake * DT * Scale;
	if (LastBrake > 0.1)
		LastCoastMode = "brake";
	else if (LastCoastMode == "none" || LastCoastMode == "drive")
	{
		if (Abs(GasAbs) <= 0.05)
			LastCoastMode = "coast";
	}
}

function ApplyPendingImpulse()
{
	local vector DeltaVM, ImpulseNs, PointM;
	if (VSize(PendingImpulseUU) < 0.1)
		return;
	DeltaVM = class'HB2WorldQuery'.static.UUToMVec(PendingImpulseUU);
	ImpulseNs = DeltaVM * MassKg;
	PointM.X = Core.OutPosX_m;
	PointM.Y = Core.OutPosY_m;
	PointM.Z = Core.OutPosZ_m;
	if (!Core.NativeApplyImpulseAtPoint(
		ImpulseNs.X, ImpulseNs.Y, ImpulseNs.Z,
		PointM.X, PointM.Y, PointM.Z))
		Warn("HB2_IMPULSE FAIL COM impulseNs="$ImpulseNs$" pointM="$PointM);
	PendingImpulseUU = vect(0,0,0);
}

function bool ImpulseAtOffsetUU(vector DeltaVelUU, vector OffsetUU)
{
	local vector DeltaVM, ImpulseNs, PointM;
	DeltaVM = class'HB2WorldQuery'.static.UUToMVec(DeltaVelUU);
	ImpulseNs = DeltaVM * MassKg;
	PointM.X = Core.OutPosX_m;
	PointM.Y = Core.OutPosY_m;
	PointM.Z = Core.OutPosZ_m;
	PointM += class'HB2WorldQuery'.static.UUToMVec(OffsetUU);
	return Core.NativeApplyImpulseAtPoint(
		ImpulseNs.X, ImpulseNs.Y, ImpulseNs.Z,
		PointM.X, PointM.Y, PointM.Z);
}

// Equal and opposite impulses at the lower left/right sides. Translation
// cancels; the requested yaw delta is carried by angular momentum in Core3D.
function bool ApplyYawImpulseCouple(float DeltaOmegaZ)
{
	local vector Fwd, Right, ComM, LeftPointM, RightPointM;
	local vector LeftImpulse, RightImpulse;
	local float HalfYM, HalfZM, Izz, J;
	if (Core == None || !Core.bReady || Abs(DeltaOmegaZ) < 0.0001)
		return False;
	HalfYM = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Y);
	HalfZM = class'HB2WorldQuery'.static.UUToM(ChassisHalfUU.Z);
	Izz = BoxInertiaKgM2(2);
	J = Izz * DeltaOmegaZ / (2.0 * HalfYM);
	Fwd.X = Cos(Core.OutYaw_rad); Fwd.Y = Sin(Core.OutYaw_rad); Fwd.Z = 0;
	Right.X = -Fwd.Y; Right.Y = Fwd.X; Right.Z = 0;
	ComM.X = Core.OutPosX_m; ComM.Y = Core.OutPosY_m; ComM.Z = Core.OutPosZ_m;
	LeftPointM = ComM + Right * HalfYM + vect(0,0,-1) * HalfZM;
	RightPointM = ComM - Right * HalfYM + vect(0,0,-1) * HalfZM;
	LeftImpulse = -Fwd * J;
	RightImpulse = Fwd * J;
	if (!Core.NativeApplyImpulseAtPoint(
		LeftImpulse.X, LeftImpulse.Y, LeftImpulse.Z,
		LeftPointM.X, LeftPointM.Y, LeftPointM.Z))
		return False;
	return Core.NativeApplyImpulseAtPoint(
		RightImpulse.X, RightImpulse.Y, RightImpulse.Z,
		RightPointM.X, RightPointM.Y, RightPointM.Z);
}

function SnapshotP13Pre()
{
	P13OmegaPre.X = Core.OutAngX_radps;
	P13OmegaPre.Y = Core.OutAngY_radps;
	P13OmegaPre.Z = Core.OutAngZ_radps;
	P13VelPreM.X = Core.OutVelX_mps;
	P13VelPreM.Y = Core.OutVelY_mps;
	P13VelPreM.Z = Core.OutVelZ_mps;
}

function LogP13ContactAfterStep()
{
	local vector J, RM;
	local float Omega0, Omega1, Inertia, Jn;
	if (!bDiagnosticLog || Core == None || ContactCount <= 0)
		return;
	P13OmegaPost.X = Core.OutAngX_radps;
	P13OmegaPost.Y = Core.OutAngY_radps;
	P13OmegaPost.Z = Core.OutAngZ_radps;
	P13VelPostM.X = Core.OutVelX_mps;
	P13VelPostM.Y = Core.OutVelY_mps;
	P13VelPostM.Z = Core.OutVelZ_mps;
	Omega0 = VSize(P13OmegaPre);
	Omega1 = VSize(P13OmegaPost);
	if (P13ContactLogCount >= 96)
		return;
	if (Core.OutUniqueContacts < 2.0 && Abs(LastContactNormal.Z) > 0.92
		&& Omega0 < 2.0 && Omega1 < 2.0 && Abs(Omega1 - Omega0) < 0.75
		&& LastMaxPenUU < 2.0 && Level.TimeSeconds < NextP13LogTime)
		return;
	NextP13LogTime = Level.TimeSeconds + 0.15;
	P13ContactLogCount++;
	J = (P13VelPostM - P13VelPreM) * MassKg;
	Jn = J Dot LastContactNormal;
	RM = class'HB2WorldQuery'.static.UUToMVec(LastApplyPointUU);
	RM.X = RM.X - Core.OutPosX_m;
	RM.Y = RM.Y - Core.OutPosY_m;
	RM.Z = RM.Z - Core.OutPosZ_m;
	Inertia = 0.5 * (BoxInertiaKgM2(0) * P13OmegaPre.X * P13OmegaPre.X
		+ BoxInertiaKgM2(1) * P13OmegaPre.Y * P13OmegaPre.Y
		+ BoxInertiaKgM2(2) * P13OmegaPre.Z * P13OmegaPre.Z);
	Log("HB2_P13 t="$Level.TimeSeconds$" step="$TotalStepCount
		$" kind="$LastHitKind$" mode="$LastChassisContactMode
		$" n="$LastContactNormal$" surface="$LastSurfacePointUU$" apply="$LastApplyPointUU
		$" rUU="$LastContactRUU$" rXnUU="$LastRxNLenUU
		$" penUU="$LastMaxPenUU$" unique="$Core.OutUniqueContacts
		$" omega0="$P13OmegaPre$" omega1="$P13OmegaPost
		$" vel0="$P13VelPreM$" vel1="$P13VelPostM
		$" Jn="$Jn$" Jt="$VSize(J - LastContactNormal * Jn)$" rXJ="$VSize(RM Cross J)
		$" keLin0="$(0.5 * MassKg * (P13VelPreM Dot P13VelPreM))
		$" keLin1="$(0.5 * MassKg * (P13VelPostM Dot P13VelPostM))
		$" Ikgm2="$BoxInertiaKgM2(0)$","$BoxInertiaKgM2(1)$","$BoxInertiaKgM2(2)
		$" keAng0="$Inertia
		$" keAng1="$(0.5 * (BoxInertiaKgM2(0) * P13OmegaPost.X * P13OmegaPost.X
			+ BoxInertiaKgM2(1) * P13OmegaPost.Y * P13OmegaPost.Y
			+ BoxInertiaKgM2(2) * P13OmegaPost.Z * P13OmegaPost.Z)));
}

function LogP13CAfterStep()
{
	local vector J;
	local float Omega0, Omega1, Jn;
	if (!bDiagnosticLog || Core == None)
		return;
	if (P13CLogCount >= 24)
		return;
	if (!bP13HSLatch && LastSweepHitTime >= 0.999)
		return;
	P13OmegaPost.X = Core.OutAngX_radps;
	P13OmegaPost.Y = Core.OutAngY_radps;
	P13OmegaPost.Z = Core.OutAngZ_radps;
	P13VelPostM.X = Core.OutVelX_mps;
	P13VelPostM.Y = Core.OutVelY_mps;
	P13VelPostM.Z = Core.OutVelZ_mps;
	Omega0 = VSize(P13OmegaPre);
	Omega1 = VSize(P13OmegaPost);
	if (ContactCount <= 0 && Abs(Omega1 - Omega0) < 0.25 && LastSweepHitTime >= 0.999)
		return;
	if (LastSweepHitTime >= 0.999 && LastChassisContactMode == "plane_com"
		&& Abs(Omega1 - Omega0) < 0.50)
		return;
	P13CLogCount++;
	J = (P13VelPostM - P13VelPreM) * MassKg;
	Jn = J Dot LastContactNormal;
	Log("HB2_P13C tag="$P13CTag$" t="$Level.TimeSeconds$" step="$TotalStepCount$" sub="$LastSimSubIndex
		$" dt="$LastStepDt$" hitTime="$LastSweepHitTime
		$" com="$LastProposedUU$" toi="$LastToiUU
		$" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ
		$" vel0="$P13VelPreM$" omega0="$P13OmegaPre
		$" n="$LastContactNormal$" penUU="$LastMaxPenUU
		$" added="$LastManifoldAdded$" mode="$LastChassisContactMode
		$" sepsP="$LastCornerSepProposed$" sepsT="$LastCornerSepToi
		$" fid="$LastFeatureBase$" unique="$Core.OutUniqueContacts
		$" omega1="$P13OmegaPost$" vel1="$P13VelPostM
		$" Jn="$Jn$" Jt="$VSize(J - LastContactNormal * Jn)
		$" rXnUU="$LastRxNLenUU$" accum="$AccumDt$" maxSub="$MaxSubsteps);
}

function float LandingRollRate(vector Fwd)
{
	return Core.OutAngX_radps*Fwd.X + Core.OutAngY_radps*Fwd.Y
		+ Core.OutAngZ_radps*Fwd.Z;
}

function LogLandingTrace(float TireD, float AntiRollD)
{
	local vector Fwd, Right, Up, R, AxisUp, J;
	local float Align, SuspensionD, TotalD, Load, Torque, Ixx;
	local int i;
	GetAxes(Rotation, Fwd, Right, Up);
	Ixx=FMax(1.0,BoxInertiaKgM2(0));
	for(i=0;i < WheelCount;i++)
	{
		AxisUp=Normal(-(SuspensionAxisBody[i] >> Rotation));
		Align=AxisUp Dot Normal(LastWheelNormal[i]);
		Load=WheelLoadAt(i);
		Torque=0;
		if(Load>0 && Align>0.001)
		{
			R=class'HB2WorldQuery'.static.UUToMVec(SuspensionAttachmentUU[i] >> Rotation);
			J=AxisUp * (Load / Align);
			Torque=(R Cross J) Dot Fwd;
		}
		SuspensionD+=Torque*FixedDt/Ixx;
		Log("HB2_LAND_W t="$Level.TimeSeconds$" step="$TotalStepCount$" i="$i$" N="$Load
			$" spring="$LastWheelSpringN[i]$" damper="$LastWheelDamperN[i]$" bump="$LastWheelBumpN[i]
			$" L="$LastWheelLengthUU[i]$" normal="$LastWheelNormal[i]$" src="$LastWheelContactSource[i]
			$" Fx="$LastTireFx[i]$" Fy="$LastTireFy[i]$" suspTorque="$Torque);
	}
	TotalD=LandingRollRate(Fwd)-(P13OmegaPre Dot Fwd);
	Log("HB2_LAND t="$Level.TimeSeconds$" step="$TotalStepCount$" wheels="$WheelContactCount
		$" chassis="$ContactCount$" mode="$LastChassisContactMode$" roll="$Core.OutRoll_rad
		$" before="$(P13OmegaPre Dot Fwd)$" rollRate="$LandingRollRate(Fwd)$" total="$TotalD
		$" tireAero="$TireD$" antiRoll="$AntiRollD$" susp="$SuspensionD
		$" residual="$(TotalD-TireD-AntiRollD-SuspensionD)$" velZ="$Core.OutVelZ_mps);
}

function V114DampLanding(vector BeforeVel,bool bWasAirborne)
{
 local vector N,V,P,J;
 local float Incoming,Outgoing,Limit;
 if(!bV114LandingDamping || !bWasAirborne || ContactCount<=0 || LastHitActor!=Level)return;
 N=Normal(LastContactNormal);
 if(N.Z<0.65 || BeforeVel.Z>-2.5)return;
 Incoming=-(BeforeVel Dot N);
 if(Incoming<2.5)return;
 V.X=Core.OutVelX_mps;V.Y=Core.OutVelY_mps;V.Z=Core.OutVelZ_mps;
 Outgoing=V Dot N;
 Limit=FMax(0.4,Incoming*0.25);
 if(Outgoing<=Limit)return;
 // At COM: remove only rebound normal velocity, preserve tangential and angular momentum.
 J=N*(Limit-Outgoing)*MassKg;
 P.X=Core.OutPosX_m;P.Y=Core.OutPosY_m;P.Z=Core.OutPosZ_m;
 if(Core.NativeApplyImpulseAtPoint(J.X,J.Y,J.Z,P.X,P.Y,P.Z))
 {
  V114LandingEvents++;V114LastReboundBefore=Outgoing;V114LastReboundAfter=Limit;
  if(bDiagnosticLog && V114LandingEvents<=12)Log("HB2_V114_LANDING incoming="$Incoming$" rebound="$Outgoing$" limit="$Limit);
 }
}
function V132AuditStep(vector PoseResult)
{
 local vector A;
 if(!bV132MotionAudit)return;
 // Existing strict overlap is already confirmed at t=0; avoid redundant search.
 V132Samples++;
 if(PoseResult.X==2){V132StartOverlap++;return;}
 A=Core.NativeV132Audit();
 V132Calls+=int(A.Y);
 if(A.X==-1)V132Clear++;
 else if(A.X<0)V132Unknown++;
 else if(A.X==0)V132StartOverlap++;
 else V132MotionOverlap++;
 if(A.Z>0)V132Uncertain++;
 if(A.X>0 && A.X<=1 && PoseResult.Y==0 && V132MotionOverlap<=12)
  Log("HB2_V132_TRANSIENT body="$Self$" step="$TotalStepCount$" sample="$A.X$" calls="$A.Y$" earlierUncertain="$A.Z);
}
function V132AuditFallback(vector Center,vector N)
{
 local vector P,H,Start;
 local float Dist,Span,Depth;
 local Actor Hit;
 if(!bV132MotionAudit || !bV13Diagnostic)return;
 V132FallbackChecks++;
 N=Normal(N);
 Span=VSize(ChassisHalfUU)+8;
 Start=Center+N*Span;
 if(class'HB2WorldQuery'.static.GroundQuery(Self,Start,-N,2*Span,False,P,H,Dist,Hit)
  && Hit==Level && (Normal(H) Dot N)>0.98)
 {
  Depth=V111LocalDepth(Center,P,N);
  if(Depth>0.05)V132FallbackVerified++;
 }
 if(V132FallbackChecks<=8)Log("HB2_V132_FALLBACK body="$Self$" step="$TotalStepCount$" checks="$V132FallbackChecks$" verified="$V132FallbackVerified$" depthUU="$Depth);
}
function V131AuditStep()
{
 local vector A;
 if(!bV131ConvexAudit)return;
 A=Core.NativeV131Audit();V131Samples++;
 V132AuditStep(A);
 if(A.X<0 || A.Y<0 || A.Z==-2)V131Unknown++;
 if(A.Y==0)V131Clear++;
 if(A.Y==1)V131Boundary++;
 if(A.Y==2)V131Overlap++;
 if(A.Z>=0){V131EndBound++;if(A.Y==0)V131Rejected++;}
 if(A.X==0 && A.Y==2)V131NewOverlap++;
 if(V131Samples%60==0 && bV132MotionAudit)Log("HB2_V132_AUDIT body="$Self$" steps="$V132Samples$" clear="$V132Clear$" startOverlap="$V132StartOverlap$" motionOverlap="$V132MotionOverlap$" unknown="$V132Unknown$" uncertain="$V132Uncertain$" calls="$V132Calls$" fallback="$V132FallbackChecks$" verified="$V132FallbackVerified);
 if(V131Samples%60==0)Log("HB2_V131_AUDIT body="$Self$" steps="$V131Samples$" clear="$V131Clear$" boundary="$V131Boundary$" overlap="$V131Overlap$" endBound="$V131EndBound$" rejected="$V131Rejected$" newOverlap="$V131NewOverlap$" unknown="$V131Unknown);
}
function V13AuditStep()
{
 local vector A;
 if(!bV13Diagnostic || !bSuspensionEnabled || !ModernVehicleProfileActive())return;
 A=Core.NativeV13Audit();V13Samples++;
 V131AuditStep();
 if(A.X==-2 || A.Y==-2 || A.Z==-2)V13Unknown++;
 if(A.Y>=0)V13Bound++;
 if(A.Z>=0)V13Corner++;
 if(A.X>0 && A.X<=1)
 {
  V13CenterEnter++;
  Log("HB2_V13_CENTER_CROSS body="$Self$" step="$TotalStepCount$" toi="$A.X$" before="$Location$" afterM="$Core.OutPosX_m$","$Core.OutPosY_m$","$Core.OutPosZ_m$" contacts="$ContactCount$" wheels="$WheelContactCount);
 }
 if(A.X==0)V13CenterSolid++;
 if(V13Samples%60==0)Log("HB2_V13_AUDIT body="$Self$" steps="$V13Samples$" unknown="$V13Unknown$" bound="$V13Bound$" corner="$V13Corner$" centerCross="$V13CenterEnter$" centerAtStart="$V13CenterSolid);
}
function V135Capture()
{
 local int I;
 if(!bV135WheelAudit || (TotalStepCount+1)%6!=0 || !bSuspensionEnabled)return;
 V135PreviousSteer=LastEffectiveSteerRad;
 for(I=0;I<WheelCount;I++)
 {
  V135PreviousLength[I]=LastWheelLengthUU[I];
  if(V135PreviousLength[I]<0.5 && PrevWheelHadContact[I]==0)V135PreviousLength[I]=SuspensionRestUU[I];
 }
}
function bool V1336PostStep()
{
 local vector A,L,PrevL;
 local int I;
 local float Steer,LengthUU,PrevSteer,Mark,Elapsed;
 if(!bSuspensionEnabled || !ModernVehicleProfileActive() || bArmorDestroyed)return False;
 if(bV134Guard || bV13Diagnostic)
 {
  A=Core.NativeV134Guard(bV134Guard);
  if(A.X>0)V134Candidates++;
  if(A.X==2)
  {
   V134Applied++;
   if(V134Applied<=12)Log("HB2_V134_GUARD body="$Self$" step="$TotalStepCount$" fraction="$A.Y);
  }
  if(A.X<0)V134Unresolved++;
 }
 if(bV141MoverGuard && A.X!=2)
 {
  Mark=AppSeconds();
  A=Core.V141MoverGuard(True);
  Elapsed=AppSeconds()-Mark;
  V141MoverSec+=Elapsed;V141MoverPeakSec=FMax(V141MoverPeakSec,Elapsed);
  V141MoverChecks+=int(A.Y);
  if(A.X==2)V141MoverApplied++;else V141MoverUnknown+=int(A.Z);
 }
 if(bV141WarmStart)
 {
  A=Core.V141ManifoldStats();
  V141WarmMatches+=int(A.Y);V141WarmReused+=int(A.Z);
 }
 if(TotalStepCount%60==0 && (bV141MoverGuard || bV141WarmStart))
  Log("HB2_V141 body="$Self$" step="$TotalStepCount$" moverChecks="$V141MoverChecks$" applied="$V141MoverApplied$" unknown="$V141MoverUnknown$" moverMs="$(1000*V141MoverSec)$" moverPeakMs="$(1000*V141MoverPeakSec)$" warmMatches="$V141WarmMatches$" warmReused="$V141WarmReused);
 if(bV135WheelAudit && TotalStepCount%6==0)
 {
  for(I=0;I<WheelCount;I++)
  {
   LengthUU=LastWheelLengthUU[I];
   if(LengthUU<0.5 && PrevWheelHadContact[I]==0)LengthUU=SuspensionRestUU[I];
   L=SuspensionAttachmentUU[I]+Normal(SuspensionAxisBody[I])*LengthUU;
   Steer=0;if(I<2)Steer=V14WheelSteer(I,LastEffectiveSteerRad);
   A=Core.NativeV135Wheel(L,WheelRadiusUU[I],WheelHalfWidthUU(I),Steer);
   V135Samples++;
   if(A.X==0)V135Clear++;else if(A.X==2)V135Overlap++;else if(A.X==1)V135Ambiguous++;else V135Unknown++;
   PrevL=SuspensionAttachmentUU[I]+Normal(SuspensionAxisBody[I])*V135PreviousLength[I];
   PrevSteer=0;if(I<2)PrevSteer=V14WheelSteer(I,V135PreviousSteer);
   A=Core.NativeV135Sweep(PrevL,L,WheelRadiusUU[I],WheelHalfWidthUU(I),PrevSteer,Steer);
   V135SweepCalls+=int(A.Y);
   if(A.Z>0)V135SweepUncertain++;
   if(A.X==-1)V135SweepClear++;else if(A.X<0)V135SweepUnknown++;else V135SweepOverlap++;
  }
 }
 if(TotalStepCount%60==0 && bV13Diagnostic)
  Log("HB2_V1336 body="$Self$" step="$TotalStepCount$" candidates="$V134Candidates$" applied="$V134Applied$" unresolved="$V134Unresolved$" wheelSamples="$V135Samples$" wheelClear="$V135Clear$" wheelOverlap="$V135Overlap$" wheelAmbiguous="$V135Ambiguous$" wheelUnknown="$V135Unknown$" recovered="$V136Recovered);
 if(TotalStepCount%60==0 && bV13Diagnostic && bV135WheelAudit)Log("HB2_V135_SWEEP body="$Self$" step="$TotalStepCount$" samples="$V135Samples$" clear="$V135SweepClear$" overlap="$V135SweepOverlap$" unknown="$V135SweepUnknown$" uncertain="$V135SweepUncertain$" calls="$V135SweepCalls);
 // Store only grounded upright poses, not the last arbitrary location.
 if(bV136Recovery && Core.NativeV136Recovery(WheelContactCount==WheelCount && Abs(Core.OutPitch_rad)<0.40 && Abs(Core.OutRoll_rad)<0.40 && Core.OutAngularSpeed_radps<2,WheelContactCount==0,(CrushDriver!=None || (ExternalSeat!=None && ExternalSeat.Driver!=None) || bDriverActive)))
 {
  V136Recovered++;
  V143AppliedSteer=0;
  ClearWheelContactHistory();
  for(I=0;I<WheelCount;I++){WheelOmegaRadps[I]=0;V14Slip[I]=0;LastWheelLengthUU[I]=SuspensionRestUU[I];}
  WheelContactCount=0;PawnContact=None;PendingImpulseUU=vect(0,0,0);
  Log("HB2_V136_RECOVER body="$Self$" step="$TotalStepCount$" count="$V136Recovered);
  return True;
 }
 return False;
}
function bool V141Step(float DT)
{
 if(bV141WarmStart && ModernVehicleProfileActive())return Core.V141StepSuspended(DT,True);
 return Core.NativeStepSuspended(DT);
}
function float V15Now()
{
 if(bV15Profile && Core!=None)return Core.V15Clock();
 return AppSeconds();
}
function V15Begin()
{
 local int I;
 if(Core==None)return;
 for(I=0;I<5;I++){V15TraceCount[I]=0;V15TraceSec[I]=0;}
 PerfSusp=0;PerfContacts=0;PerfTires=0;PerfNative=0;PerfSync=0;PerfTotal=0;PerfPeak=0;PerfSteps=0;PerfFrames=0;V15PostSec=0;V15NextReport=120;
 Core.V15ProfileEnable(True);bV15Started=True;
}
function V15Report()
{
 local vector Geo,Solver,Prep;
 local int I,Count;
 local float TraceSec;
 if(!bV15Started || Core==None)return;
 Geo=Core.V15NativeStats(0);Solver=Core.V15NativeStats(1);Prep=Core.V15NativeStats(2);
 for(I=0;I<5;I++){Count+=V15TraceCount[I];TraceSec+=V15TraceSec[I];}
 Log("HB2_V15_PROFILE body="$Self$" steps="$PerfSteps$" calls="$PerfFrames$" totalMs="$(1000*PerfTotal)$" suspMs="$(1000*PerfSusp)$" contactMs="$(1000*PerfContacts)$" tireMs="$(1000*PerfTires)$" stepMs="$(1000*PerfNative)$" postMs="$(1000*V15PostSec)$" syncMs="$(1000*PerfSync)$" peakCallMs="$(1000*PerfPeak));
 Log("HB2_V15_QUERY body="$Self$" traceCount="$Count$" traceMs="$(1000*TraceSec)$" ground="$V15TraceCount[0]$" sweep="$V15TraceCount[1]$" surface="$V15TraceCount[2]$" footprint="$V15TraceCount[3]$" pawn="$V15TraceCount[4]$" nativeGeoCalls="$int(Geo.X)$" nativeGeoMs="$Geo.Y$" nativeStepCalls="$int(Solver.X)$" nativeStepMs="$Solver.Y$" prepCalls="$int(Prep.X)$" prepMs="$Prep.Y);
}
function V151Report()
{
 local vector A,B,C,D;
 local int I;
 if(!bV151Shadow || Core==None)return;
 A=Core.V151Stats(0);B=Core.V151Stats(1);C=Core.V151Stats(2);
 Log("HB2_V151_SHADOW body="$Self$" steps="$TotalStepCount$" queries="$int(A.X)$" repeats="$int(A.Y)$" samePhase="$int(A.Z)$" sameResult="$int(B.X)$" changed="$int(B.Y)$" overflow="$int(B.Z)$" worldSame="$int(C.X)$" missSame="$int(C.Y)$" otherSame="$int(C.Z));
 for(I=0;I<5;I++){D=Core.V151Stats(3+I);Log("HB2_V151_KIND kind="$I$" queries="$int(D.X)$" repeats="$int(D.Y)$" phaseSameResult="$int(D.Z));}
}
function bool V171Enabled()
{
 local HB2TestGame G;
 G=HB2TestGame(Level.Game);
 return G!=None && G.bV171Dynamics && bSuspensionEnabled && ModernVehicleProfileActive() && !bArmorDestroyed;
}
function bool V171UnifiedStep(float DT,vector ProposedUU)
{
 local array<vector> Specs,Controls,History,Results;
 local int I;
 local float RadiusM,Drive;
 local bool bAudit;
 bAudit=HB2TestGame(Level.Game).bV172AuditCCD;
  Specs.SetSize(WheelCount);Controls.SetSize(WheelCount);History.SetSize(WheelCount);
 if(HB2TestGame(Level.Game).bV176Tune){
  Specs.SetSize(WheelCount+3);
  if(bAntiRollEnabled){Specs[WheelCount].X=FrontAntiRollNpm;Specs[WheelCount].Y=RearAntiRollNpm;Specs[WheelCount].Z=AntiRollDampingNs;Specs[WheelCount+1].X=AntiRollMaxForceN;}
  Specs[WheelCount+1].Y=8.0;Specs[WheelCount+1].Z=TireLateralSlipCoeff;if(V185Enabled()){if(HB2TestGame(Level.Game).bV187Adaptive)Specs[WheelCount+1].Z*=1+(HB2TestGame(Level.Game).V187GripScale-1)*V185Support;else Specs[WheelCount+1].Z*=HB2TestGame(Level.Game).V187GripScale;}
  Specs[WheelCount+2].X=AeroDragNsp2;Specs[WheelCount+2].Y=0.03;Specs[WheelCount+2].Z=V179RoadLimit();
 }
 LastEffectiveSteerRad=EffectiveSteerRad();
 if(ModernTorqueDriveActive())UpdateTorque4WD(DT,True);
 else Drive=LastGas*DesiredDriveAccelMps2()*MassKg/float(WheelCount);
 for(I=0;I<WheelCount;I++){
  RadiusM=class'HB2WorldQuery'.static.UUToM(WheelRadiusUU[I]);
  Specs[I].X=RadiusM;Specs[I].Y=FMax(1,WheelInertiaKgM2);Specs[I].Z=TireMu;
  if(I<2)Controls[I].X=V14WheelSteer(I,LastEffectiveSteerRad);else Controls[I].X=0;
  if(ModernTorqueDriveActive())Controls[I].Y=WheelDriveTorqueNm[I];
  else Controls[I].Y=Drive*RadiusM;
  Controls[I].Z=FClamp(FMax(LastBrake,V180DirectionBrake),0,1)*WheelBrakeTorqueNm+Abs(WheelOmegaRadps[I])*WheelBearingDampingNms+RollingResistanceCoeff*WheelLoadAt(I)*RadiusM;
  History[I].X=WheelOmegaRadps[I];History[I].Y=WheelSpinRad[I];History[I].Z=class'HB2WorldQuery'.static.UUToM(V155HardMinUU(I));
 }
 if(!Core.V171Step(DT,WheelCount,Specs,Controls,History,Results,ProposedUU,bAudit)){
  if(Results.Size()>WheelCount)Log("HB2_V171_REJECT body="$Self$" stage="$Results[WheelCount].X);
  return False;
 }
  WheelContactCount=0;
 for(I=0;I<WheelCount;I++){
  LastWheelLengthUU[I]=Results[I].X;WheelOmegaRadps[I]=Results[I].Y;WheelSpinRad[I]=Results[I].Z;
  PrevWheelHadContact[I]=int(WheelLoadAt(I)>1.0);WheelContactCount+=PrevWheelHadContact[I];
  // Unified solver owns tire impulses, but torque allocation still needs
  // the contact engagement ramp formerly maintained by ApplyOneWheelTire.
  if(PrevWheelHadContact[I]==0)TireContactBlend[I]=0;
  else if(TireContactRiseTime>0)TireContactBlend[I]=FClamp(TireContactBlend[I]+DT/TireContactRiseTime,0,1);
  else TireContactBlend[I]=1;
 }
 if(TotalStepCount%60==0)Log("HB2_V171 body="$Self$" step="$TotalStepCount$" residualMuPen="$Results[WheelCount]$" ccd="$Results[WheelCount+1]$" ccdWork="$Results[WheelCount+2]);
 return True;
}

function SimStep(float DT)
{
	local vector PrevUU, ProposedUU, PredVelM, TraceForward, LandingBefore;
	local float TraceTireD, TraceBarD, PerfStart, PerfMark;
	local int Steps,V158RawIndex;
 local bool bWasAirborne,bV136Restored,bUnified,bStepOK;

	if (Role!=ROLE_Authority || !bReady || Core == None || !Core.bReady)
		return;

	if(bV15Profile && !bV15Started)V15Begin(); if(!bV15Profile && bV15Started){Core.V15ProfileEnable(False);bV15Started=False;} if(bV10Profile || bV15Profile) { PerfStart=V15Now(); PerfFrames++; }
 bUnified=V171Enabled();
 KWISample();
 EnsurePawnCollisionManager(DT);
 ApplyPendingImpulse();
	AccumDt += DT;
	if (AccumDt > FixedDt * MaxSubsteps)
	{
		Log("HB2 WARN: sim overload drop accum="$AccumDt);
		AccumDt = FixedDt * MaxSubsteps;
	}
	Steps = 0;
	while (AccumDt >= FixedDt && Steps < MaxSubsteps)
	{
		if(bV151Shadow){Core.V151BeginStep();V151Phase=1;}
        PrevUU.X = class'HB2WorldQuery'.static.MToUU(Core.OutPosX_m);
		PrevUU.Y = class'HB2WorldQuery'.static.MToUU(Core.OutPosY_m);
		PrevUU.Z = class'HB2WorldQuery'.static.MToUU(Core.OutPosZ_m);

		PredVelM.X = Core.OutVelX_mps;
		PredVelM.Y = Core.OutVelY_mps;
		PredVelM.Z = Core.OutVelZ_mps;
		PredVelM = PredVelM * Exp(-CoreLinearDamping * FixedDt);
		PredVelM = PredVelM + CoreGravityMps2 * FixedDt;
		ProposedUU = PrevUU + class'HB2WorldQuery'.static.MToUUVec(PredVelM * FixedDt);

		if(PawnCollisionManager!=None && !bArmorDestroyed)PawnCollisionManager.CaptureWheels();
 LastSimSubIndex = Steps;
		LastStepDt = FixedDt;
		SnapshotP13Pre();
  if(bV158Recorder)V158Begin();
 bWasAirborne=(WheelContactCount==0);LandingBefore=P13VelPreM;
 if(bV10Profile || bV15Profile) PerfMark=V15Now();
		if (bSuspensionEnabled)
		{
			V135Capture();
   KWIPlaneAge=FClamp(AccumDt,0,0.1);
   V143UpdateSteering(FixedDt);
   GatherSuspensionHits(PrevUU);
   if(bV158Sample)for(V158RawIndex=0;V158RawIndex<WheelCount;V158RawIndex++)V158RawLength[V158RawIndex]=LastWheelLengthUU[V158RawIndex];
			Core.V14SetJounce(bV14Jounce && ModernVehicleProfileActive(),WheelCount);
            if (!bUnified && !Core.NativePrepareSuspension())
			{
				StepFailureCount++;
				bLastStepOK = False;
				Warn("HB2_STEP FAIL suspension_prepare count="$StepFailureCount);
				AccumDt -= FixedDt;
				Steps++;
				if(bV151Shadow)V151Phase=0;continue;
			}
		}
		if(bV10Profile || bV15Profile) { PerfSusp+=V15Now()-PerfMark; PerfMark=V15Now(); }
 if(bV151Shadow)V151Phase=2;
 GatherContactsV2(PrevUU, ProposedUU);
 if(bV10Profile || bV15Profile) { PerfContacts+=V15Now()-PerfMark; PerfMark=V15Now(); }
		if(bV151Shadow)V151Phase=3;
        if(!bUnified)ApplyLongitudinalForces(FixedDt);
		if(bLogLandingTrace)
		{
			TraceForward=vector(Rotation);
			TraceTireD=LandingRollRate(TraceForward)-(P13OmegaPre Dot TraceForward);
		}
		if(!bUnified)UpdateEngineAudio();
		if(!bUnified)ApplyAntiRollBars(FixedDt);
		if(bLogLandingTrace)
			TraceBarD=LandingRollRate(TraceForward)-(P13OmegaPre Dot TraceForward)-TraceTireD;
		if (!bUnified && bPawnSolverContactsEnabled && ModernVehicleProfileActive() && !bArmorDestroyed)
		{
			PredVelM.X = Core.OutVelX_mps;
			PredVelM.Y = Core.OutVelY_mps;
			PredVelM.Z = Core.OutVelZ_mps;
			PredVelM = PredVelM * Exp(-CoreLinearDamping * FixedDt)
				+ CoreGravityMps2 * FixedDt;
			GatherPawnContact(PrevUU, PredVelM);
		}
		else
			PawnContact = None;
		if(bV10Profile || bV15Profile) { PerfTires+=V15Now()-PerfMark; PerfMark=V15Now(); }
 if(bV158Sample)V158State(1);
 if(bUnified)bStepOK=V171UnifiedStep(FixedDt,ProposedUU);
 else if(bSuspensionEnabled)bStepOK=V141Step(FixedDt);
 else bStepOK=Core.NativeStep(FixedDt);
 if(!bStepOK)
		{
			StepFailureCount++;
			bLastStepOK = False;
			Warn("HB2_STEP FAIL atomic_reject count="$StepFailureCount$" dt="$FixedDt$" contacts="$ContactCount);
			AccumDt -= FixedDt;
			Steps++;
			if(bV151Shadow)V151Phase=0;continue;
		}
		if(bV10Profile || bV15Profile) { PerfNative+=V15Now()-PerfMark; PerfMark=V15Now(); PerfSteps++; }
 bLastStepOK = True;
 if(bV158Sample)V158State(2);
 TotalStepCount++;
 if(bV153WheelShadow && TotalStepCount%600==0)V153Report();
 if(bV151Shadow)V151Phase=4;
 V13AuditStep();
 bV136Restored=False;if(!bUnified)bV136Restored=V1336PostStep();
 if(bV158Sample)V158State(3);
 if(!bUnified && !bV136Restored && bV154Active){V154ActiveStep(FixedDt);if(TotalStepCount%600==0)V154Report();}
 if(bV158Sample)V158State(4);
 if(!bUnified)V114DampLanding(LandingBefore,bWasAirborne);
 if(!bUnified && !bV136Restored && V157Mask!=0)V157Assist(FixedDt);
 if(bV15Profile){V15PostSec+=V15Now()-PerfMark;PerfMark=V15Now();}
		if (bSuspensionEnabled)
		{
			CaptureWheelForceTelemetry();
   V137RecordJounce();
			if(bLogLandingTrace)
				LogLandingTrace(TraceTireD,TraceBarD);
			LogWheelContactIfNeeded();
			LogRideIfNeeded();
		}
		if (!IsCoreStateFinite())
		{
			NonFiniteStateCount++;
			Warn("HB2_STATE FAIL nonfinite count="$NonFiniteStateCount$" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ$" omega="$Core.OutAngX_radps$","$Core.OutAngY_radps$","$Core.OutAngZ_radps);
			AccumDt -= FixedDt;
			Steps++;
			if(bV151Shadow)V151Phase=0;continue;
		}
		if(bV151Shadow)V151Phase=5;
        if (!bUnified && !ConstrainPawnContact())
		{
			ActorSyncFailureCount++;
			Warn("HB2_SYNC FAIL pawn contact state rejected");
		}
		else if (PullCoreToActor())
 {
 if(bV136Restored)LastSafeLoc=Location;
 if(!bV136Restored)ApplyPawnCrush();
 if(!bV136Restored && PawnCollisionManager!=None && !bArmorDestroyed)PawnCollisionManager.ProcessStep(PrevUU);
 }
		if(!bUnified)AdvanceWheelSpin(FixedDt);else UpdateEngineAudio();
		UpdateVisualWheels();
		LogP13ContactAfterStep();
		LogP13CAfterStep();
 if(bV158Sample)V158End();
 if(bV151Shadow)V151Phase=0;
 if(bV10Profile || bV15Profile) PerfSync+=V15Now()-PerfMark;
		if (bP13HSLatch)
		{
			if (Core.OutAngularSpeed_radps > P13HSLatchedOmega)
				P13HSLatchedOmega = Core.OutAngularSpeed_radps;
			if (Core.OutUniqueContacts > P13HSLatchedUnique)
				P13HSLatchedUnique = Core.OutUniqueContacts;
		}

		if (LastMaxPenUU < 2.0 && Core.OutAngularSpeed_radps < 3.0
			&& Abs(Core.OutPitch_rad) < 0.40 && Abs(Core.OutRoll_rad) < 0.40
			&& WheelContactCount >= WheelCount)
			LastSafeLoc = Location;
		AccumDt -= FixedDt;
		Steps++;
	}
 if(bV151Shadow)V151Phase=0;
 if(bV10Profile || bV15Profile)
 {
  PerfMark=V15Now()-PerfStart;
  PerfTotal+=PerfMark;
  PerfPeak=FMax(PerfPeak,PerfMark);
  if(bV15Profile){if(PerfSteps>=V15NextReport){V15Report();V15NextReport=PerfSteps+120;}}
  else if(Level.TimeSeconds>=PerfNext && PerfSteps>0)
  {
   Log("HB2_V101_PERF steps="$PerfSteps$" calls="$PerfFrames$" suspMs="$(1000*PerfSusp/PerfSteps)$" contactsMs="$(1000*PerfContacts/PerfSteps)$" tiresMs="$(1000*PerfTires/PerfSteps)$" nativeMs="$(1000*PerfNative/PerfSteps)$" syncMs="$(1000*PerfSync/PerfSteps)$" totalMs="$(1000*PerfTotal/PerfSteps)$" peakCallMs="$(1000*PerfPeak));
   PerfSusp=0; PerfContacts=0; PerfTires=0; PerfNative=0; PerfSync=0; PerfTotal=0; PerfPeak=0; PerfSteps=0; PerfFrames=0;
   PerfNext=Level.TimeSeconds+1.0;
  }
 }
}

simulated event Tick(float DT)
{
	Super.Tick(DT);
 if(Role!=ROLE_Authority){NetProxyTick(DT);if(bArmorDestroyed)UpdateWreckVisual();return;}
 if(bArmorDestroyed && bKeepWreck){TickWreck(DT);UpdateWreckVisual();return;}
 if(!bReady)
		return;
	if(ExternalSeat!=None)ExternalSeat.Step(DT);
 else if(Level.NetMode!=NM_Standalone && CrushDriver!=None)CrushDriver.NetApplyInput(DT);
 TickMountEngine();
 SimStep(DT);V182MixAudio(DT);
 KWIReport();
 SyncDriverSeat();
 UpdateArmor(DT);
 if(Level.NetMode!=NM_Standalone && !bArmorDestroyed)NetPublishSnapshot();
 ArmorSmokeTest();
 if(bArmorDestroyed) return;
	if (bDiagnosticLog && Level.TimeSeconds >= NextLogTime)
	{
		NextLogTime = Level.TimeSeconds + DiagnosticInterval;
		Log("HB2_P14 t="$Level.TimeSeconds$" mode="$LastCoastMode
			$" loadN="$LastLoadSumN$" wheels="$LastCoastGroundWheels
			$" vt="$LastTangentSpeedMps
			$" Jroll="$LastRollImpulseNs$" Jeng="$LastEngineImpulseNs
			$" Jbrake="$LastBrakeImpulseNs$" Jaero="$LastAeroImpulseNs
			$" Jgas="$LastThrottleImpulseNs$" gas="$LastGas$" brake="$LastBrake);
		Log("HB2_STATE t="$Level.TimeSeconds$" step="$TotalStepCount$" loc="$Location$" vel="$Velocity
			$" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ
			$" omega="$Core.OutAngX_radps$","$Core.OutAngY_radps$","$Core.OutAngZ_radps
			$" euler="$Core.OutYaw_rad$","$Core.OutPitch_rad$","$Core.OutRoll_rad
			$" actorRot="$Rotation$" contacts="$Core.OutContacts$" unique="$Core.OutUniqueContacts
			$" iterations="$Core.OutSolverIterations$" pen_m="$Core.OutMaxPen_m
			$" hit="$LastHitKind$" stepOK="$bLastStepOK$" syncOK="$bLastActorSyncOK
			$" failures="$StepFailureCount$","$ActorSyncFailureCount$","$NonFiniteStateCount);
		if (bSuspensionEnabled && ChassisProfile == "p15_vehicle")
			Log("HB2_P26A t="$Level.TimeSeconds
				$" aabbReject="$ChassisAABBRejectCount
				$" footprintReject="$ChassisFootprintRejectCount
				$" bellyPreserved="$ChassisBellyPreservedCount
				$" supportSkip="$LastChassisSkipCount$" chassisN="$ContactCount);
		if (bSuspensionEnabled && ChassisProfile == "p15_vehicle")
			Log("HB2_P26B t="$Level.TimeSeconds
				$" wheelObstacleN="$WheelObstacleContactCount
				$" wheelObstacleTotal="$WheelObstacleContactTotal
				$" obstacleProbeHitTotal="$WheelObstacleProbeHitTotal
				$" wheel="$WheelObstacleLastWheel
				$" actor="$WheelObstacleLastActor
				$" penUU="$WheelObstacleLastPenUU
				$" n="$WheelObstacleLastNormal
				$" point="$WheelObstacleLastPointUU
				$" gas="$LastGas
				$" driveA="$LastDesiredDriveAccelMps2
				$" tireMuMax="$LastTireMaxMuUtil
				$" Jdrive="$LastThrottleImpulseNs);
		if (bSuspensionEnabled)
			Log("HB2_SUSP t="$Level.TimeSeconds$" hits="$WheelContactCount$" hitFail="$SuspensionHitFailureCount
				$" w0="$Core.OutWheel0Status$","$Core.OutWheel0Length_m$","$Core.OutWheel0Compression_m$","$Core.OutWheel0Spring_N$","$Core.OutWheel0Damper_N$","$Core.OutWheel0NormalLoad_N
				$" w1="$Core.OutWheel1Status$","$Core.OutWheel1Length_m$","$Core.OutWheel1Compression_m$","$Core.OutWheel1Spring_N$","$Core.OutWheel1Damper_N$","$Core.OutWheel1NormalLoad_N
				$" w2="$Core.OutWheel2Status$","$Core.OutWheel2Length_m$","$Core.OutWheel2Compression_m$","$Core.OutWheel2Spring_N$","$Core.OutWheel2Damper_N$","$Core.OutWheel2NormalLoad_N
				$" w3="$Core.OutWheel3Status$","$Core.OutWheel3Length_m$","$Core.OutWheel3Compression_m$","$Core.OutWheel3Spring_N$","$Core.OutWheel3Damper_N$","$Core.OutWheel3NormalLoad_N);
		if (ControlProfile == "p2_tires")
		{
			LogTireTelemetry();
			if (ModernTorqueDriveActive())
				Log("HB2_DRIVETRAIN t="$Level.TimeSeconds
					$" gear="$ForwardGear$" dir="$DriveDirection$" rpm="$EngineRPM
					$" gas="$LastGas$" omega0="$WheelOmegaRadps[0]
					$" omega1="$WheelOmegaRadps[1]
					$" omega2="$WheelOmegaRadps[2]
					$" omega3="$WheelOmegaRadps[3]
					$" driveNm0="$WheelDriveTorqueNm[0]
					$" wheelSlip="$LastDriveMaxWheelSlipMps
					$" antiFrontN="$LastAntiRollFrontN
					$" antiRearN="$LastAntiRollRearN
					$" antiFail="$AntiRollImpulseFailureCount
					$" engineSound="$AmbientSound$" soundPitch="$SoundPitch$" soundRPM="$V181SoundRPM
					$" speedKmh="$(VSize(Velocity) / 52.5 * 3.6));
		}
	}
}

function ClearSimControlState()
{
	local int i;
	WheelObstacleContactCount = 0;
	WheelContactTransitionLogCount = 0;
	WheelObstacleContactTotal = 0;
	WheelObstacleProbeHitTotal = 0;
	NextWheelObstacleEventLogTime = 0;
	WheelObstacleLastPenUU = 0;
	WheelObstacleLastWheel = -1;
	WheelObstacleLastActor = None;
	WheelObstacleLastNormal = vect(0,0,0);
	WheelObstacleLastPointUU = vect(0,0,0);
	ChassisAABBRejectCount = 0;
	ChassisFootprintRejectCount = 0;
	ChassisBellyPreservedCount = 0;
	AccumDt = 0;
	PendingImpulseUU = vect(0,0,0);
	LastGas = 0;
	LastSteer = 0;
 V143AppliedSteer=0;
	LastBrake = 0;
	bDriverActive = False;
	ForwardGear = 1;
	DriveDirection = 0;
	LastEngagedDirection = 0;
	GearShiftCooldownSec = 0;
 V180DirectionBrake=0;V181SoundRPM=0;V183RPM=0;
	EngineRPM = EngineIdleRPM;
	LastEngineSoundPitch = 64;
	SoundPitch = 64;
	LastAntiRollFrontN = 0;
	LastAntiRollRearN = 0;
	LastDriveMaxWheelSlipMps = 0;
	LastYawTargetRadps = 0;
	LastYawCorrectionRadps = 0;
	LastYawControlDt = 0;
	LastCoastMode = "none";
	LastThrottleImpulseNs = 0;
	LastBrakeImpulseNs = 0;
	LastRollImpulseNs = 0;
	LastEngineImpulseNs = 0;
	LastAeroImpulseNs = 0;
	for (i = 0; i < WheelCount; ++i)
	{
		WheelSpinRad[i] = 0;
		WheelOmegaRadps[i] = 0;
		WheelDriveTorqueNm[i] = 0;
		TireContactBlend[i] = 0;
            V14Slip[i]=0;
		LastWheelHitActor[i] = None;
	}
	ClearWheelContactHistory();
	for (i = 0; i < WheelCount; ++i)
	{
		PrevTireForceMagN[i] = 0;
		MaxTireForceDeltaN[i] = 0;
		MaxTireRecontactForceN[i] = 0;
		PrevTireForceActive[i] = 0;
	}
	ClearTireTelemetry();
}

function vector UprightAABBExtent(rotator R)
{
	local vector X, Y, Z, E;
	GetAxes(R, X, Y, Z);
	E.X = Abs(X.X) * ChassisHalfUU.X + Abs(Y.X) * ChassisHalfUU.Y + Abs(Z.X) * ChassisHalfUU.Z;
	E.Y = Abs(X.Y) * ChassisHalfUU.X + Abs(Y.Y) * ChassisHalfUU.Y + Abs(Z.Y) * ChassisHalfUU.Z;
	E.Z = Abs(X.Z) * ChassisHalfUU.X + Abs(Y.Z) * ChassisHalfUU.Y + Abs(Z.Z) * ChassisHalfUU.Z;
	return E;
}

function bool UprightOBBBlocked(vector ComUU, rotator R)
{
	local vector Extent, HitLoc, HitNorm, Start, End, X, Y, Z, Corner;
	local float HitTime;
	local Actor Hit;
	local int sx, sy, sz;

	Extent = UprightAABBExtent(R);
	Start = ComUU;
	Start.Z = ComUU.Z + Extent.Z + 72.0;
	End = ComUU;
	if (class'HB2WorldQuery'.static.SweepExtent(
		Self, Start, End, Extent, True, HitLoc, HitNorm, HitTime, Hit))
	{
		if (VSize(HitLoc - ComUU) > 6.0)
			return True;
	}
	GetAxes(R, X, Y, Z);
	for (sx = -1; sx <= 1; sx += 2)
	{
		for (sy = -1; sy <= 1; sy += 2)
		{
			for (sz = -1; sz <= 1; sz += 2)
			{
				Corner = ComUU + X * (sx * ChassisHalfUU.X)
					+ Y * (sy * ChassisHalfUU.Y)
					+ Z * (sz * ChassisHalfUU.Z);
				if (class'HB2WorldQuery'.static.GroundQuery(
					Self, ComUU, Normal(Corner - ComUU),
					VSize(Corner - ComUU) * 0.96, True,
					HitLoc, HitNorm, HitTime, Hit))
					return True;
			}
		}
	}
	return False;
}

function bool ProbeUprightFloor(vector ProbeXY, out vector FloorUU, out vector FloorN)
{
	local vector Start, End, HitLoc, HitNorm, Delta;
	local float HitDist;
	local Actor Hit;

	Start = ProbeXY;
	Start.Z = ProbeXY.Z + 360;
	End = ProbeXY;
	End.Z = ProbeXY.Z - 700;
	if (!class'HB2WorldQuery'.static.GroundQuery(
		Self, Start, vect(0,0,-1), VSize(End - Start), False,
		HitLoc, HitNorm, HitDist, Hit))
		return False;
	if (VSize(HitNorm) < 0.5 || HitNorm.Z < 0.85)
		return False;
	Delta = HitLoc - ProbeXY;
	Delta.Z = 0;
	if (VSize(Delta) > 280)
		return False;
	FloorUU = HitLoc;
	FloorN = Normal(HitNorm);
	return True;
}

function bool UprightFourWheelsOk(vector ComUU, rotator R)
{
	local int i, Hits;
	local vector AttachmentUU, AxisDown, HitLoc, HitNorm;
	local float HitDistUU, LengthUU, RayLengthUU;
	local Actor Hit;

	Hits = 0;
	for (i = 0; i < WheelCount; ++i)
	{
		AttachmentUU = ComUU + (SuspensionAttachmentUU[i] >> R);
		AxisDown = Normal(SuspensionAxisBody[i] >> R);
		RayLengthUU = SuspensionMaxUU[i] + WheelRadiusUU[i] + 8.0;
		if (!class'HB2WorldQuery'.static.GroundQuery(
			Self, AttachmentUU, AxisDown, RayLengthUU, True,
			HitLoc, HitNorm, HitDistUU, Hit))
			continue;
		if (VSize(HitNorm) < 0.5 || HitNorm.Z < 0.80)
			continue;
		LengthUU = HitDistUU - WheelRadiusUU[i];
		if (LengthUU < SuspensionMinUU[i] - 4.0)
			continue;
		if (LengthUU > SuspensionMaxUU[i] + 12.0)
			continue;
		Hits++;
	}
	return (Hits == 4);
}

function bool TryUprightCandidate(vector ProbeXY, rotator UprightRot, out vector ComUU, out vector FloorUU)
{
	local vector FloorN, Candidate;
	local int Lift;
	local float Height;

	if (!ProbeUprightFloor(ProbeXY, FloorUU, FloorN))
		return False;
	Height = ChassisSpawnHeightUU();
	for (Lift = 0; Lift < 3; ++Lift)
	{
		Candidate = FloorUU;
		Candidate.Z = FloorUU.Z + Height + Lift * 24.0;
		if (UprightOBBBlocked(Candidate, UprightRot))
			continue;
		if (!UprightFourWheelsOk(Candidate, UprightRot))
			continue;
		ComUU = Candidate;
		return True;
	}
	return False;
}

function bool FindSafeUprightLoc(rotator UprightRot, out vector ComUU, out vector FloorUU)
{
	local vector Probe, Origin, Hub;
	local int Pass, Step, Dir;
	local float Rad, Ang;

	Origin = Location;
	if (VSize(LastSafeLoc) > 1.0 && TryUprightCandidate(LastSafeLoc, UprightRot, ComUU, FloorUU))
		return True;
	if (TryUprightCandidate(Origin, UprightRot, ComUU, FloorUU))
		return True;

	for (Pass = 0; Pass < 2; ++Pass)
	{
		if (Pass == 0)
			Hub = Origin;
		else
			Hub = LastSafeLoc;
		if (Pass == 1 && VSize(Hub - Origin) < 8.0)
			continue;
		for (Step = 0; Step < 24; ++Step)
		{
			Rad = 120.0 * (1 + (Step / 8));
			Dir = Step % 8;
			Ang = Dir * 0.785398;
			Probe = Hub;
			Probe.X = Hub.X + Rad * Cos(Ang);
			Probe.Y = Hub.Y + Rad * Sin(Ang);
			if (TryUprightCandidate(Probe, UprightRot, ComUU, FloorUU))
				return True;
		}
	}
	return False;
}

function bool RecoverUpright()
{
	local rotator UprightRot, SavedRot;
	local vector ComUU, FloorUU, Vel, Omega;
	local float KeepYaw, YawErr;

	bLastRecoverOK = False;
	LastRecoverReason = "not_attempted";
	if (Role!=ROLE_Authority || !bReady || Core == None || !Core.bReady)
	{
		LastRecoverReason = "core_not_ready";
		Warn("HB2_RESET FAIL reason="$LastRecoverReason);
		return False;
	}

	KeepYaw = Core.OutYaw_rad;
	LastRecoverYawRad = KeepYaw;
	UprightRot.Yaw = int(KeepYaw * 10430.3783505);
	UprightRot.Pitch = 0;
	UprightRot.Roll = 0;

	if (!FindSafeUprightLoc(UprightRot, ComUU, FloorUU))
	{
		LastRecoverReason = "no_safe_obb_location";
		Warn("HB2_RESET FAIL reason="$LastRecoverReason$" from="$Location
			$" yaw="$KeepYaw$" half="$ChassisHalfUU);
		return False;
	}

	ClearSimControlState();
	SavedRot = Rotation;
	Velocity = vect(0,0,0);
	if (!SetLocation(ComUU, UprightRot))
	{
		SetRotation(SavedRot);
		LastRecoverReason = "setlocation_rejected";
		ActorSyncFailureCount++;
		Warn("HB2_RESET FAIL reason="$LastRecoverReason$" target="$ComUU);
		return False;
	}
	Velocity = vect(0,0,0);
	if (!PushActorToCore(vect(0,0,0)))
	{
		LastRecoverReason = "nativesetrigidstate_rejected";
		StepFailureCount++;
		Warn("HB2_RESET FAIL reason="$LastRecoverReason$" target="$ComUU$" rot="$UprightRot);
		return False;
	}

	Vel.X = Core.OutVelX_mps; Vel.Y = Core.OutVelY_mps; Vel.Z = Core.OutVelZ_mps;
	Omega.X = Core.OutAngX_radps; Omega.Y = Core.OutAngY_radps; Omega.Z = Core.OutAngZ_radps;
	YawErr = Core.OutYaw_rad - KeepYaw;
	while (YawErr > 3.141593)
		YawErr = YawErr - 6.283185;
	while (YawErr < -3.141593)
		YawErr = YawErr + 6.283185;
	if (Abs(Core.OutPitch_rad) > 0.03 || Abs(Core.OutRoll_rad) > 0.03
		|| Abs(YawErr) > 0.12 || VSize(Vel) > 0.05 || VSize(Omega) > 0.05)
	{
		LastRecoverReason = "core_quat_not_upright";
		Warn("HB2_RESET FAIL reason="$LastRecoverReason
			$" euler="$Core.OutYaw_rad$","$Core.OutPitch_rad$","$Core.OutRoll_rad
			$" keepYaw="$KeepYaw$" vel="$Vel$" omega="$Omega
			$" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ);
		return False;
	}

	LastSafeLoc = ComUU;
	if (bSuspensionEnabled)
		GatherSuspensionHits(ComUU);
	if (!PullCoreToActor())
	{
		LastRecoverReason = "pull_sync_rejected";
		Warn("HB2_RESET FAIL reason="$LastRecoverReason$" target="$ComUU);
		return False;
	}
	bLastRecoverOK = True;
	LastRecoverReason = "ok";
	Log("HB2_RESET OK loc="$ComUU$" floor="$FloorUU
		$" yaw="$Core.OutYaw_rad$" pitch="$Core.OutPitch_rad$" roll="$Core.OutRoll_rad
		$" q="$Core.OutQuatW$","$Core.OutQuatX$","$Core.OutQuatY$","$Core.OutQuatZ
		$" vel="$Vel$" omega="$Omega$" wheels="$WheelContactCount
		$" actorRot="$Rotation);
	return True;
}

function ResetTo(vector Loc, vector VelUU)
{
	if (!SetLocation(Loc))
	{
		ActorSyncFailureCount++;
		Warn("HB2_RESET FAIL SetLocation target="$Loc);
		return;
	}
	if(Core!=None)Core.NativeV136Forget();
 bV157Righting=False;V157StillSteps=0;V157RunSteps=0;V157Cooldown=0;V158Head=0;V158Size=0;V158Post=0;V158Stall=0;bV158Sample=False;
 V143AppliedSteer=0;
	LastSafeLoc = Loc;
	AccumDt = 0;
	ClearWheelContactHistory();
	if (!PushActorToCore(VelUU))
	{
		StepFailureCount++;
		Warn("HB2_RESET FAIL NativeSetRigidState loc="$Loc$" vel="$VelUU);
		return;
	}
	PendingImpulseUU = vect(0,0,0);
	UpdateChassisVisuals();
	Log("HB2: reset loc="$Loc$" vel="$VelUU);
}

function ClearWheelContactHistory()
{
	local int i;
	for (i = 0; i < WheelCount; ++i)
	{
		PrevWheelHadContact[i] = 0;
		PrevWheelLengthUU[i] = 0;
		PrevWheelNormal[i] = vect(0,0,0);
		LastWheelHitUU[i] = vect(0,0,0);
		LastWheelHitActor[i] = None;
		LastWheelLengthDeltaUU[i] = 0;
		LastWheelCompressRateMps[i] = 0;
		LastWheelContactSource[i] = "none";
	}
}

function bool ArmorAllowsDamage(name D,Pawn P)
{
 if(P!=None && P.IsA('Titan') && D=='hacked')return True;
 if(D=='corroded' || D=='stung' || D=='crushed' || D=='slashed' || D=='bitten') return False;
 if(P!=None && (P.IsA('Tentacle') || P.IsA('Slith') || P.IsA('Titan') || P.IsA('Gasbag'))) return False;
 return D=='shot' || D=='exploded' || D=='jolted' || D=='zapped' || D=='shredded'
  || D=='decapitated' || D=='pulsed' || D=='energy' || D=='electrified' || D=='bullet'
  || D=='rocket' || D=='plasma' || D=='burned' || D=='gibbed' || D=='shock';
}
function ApplyArmorDamage(int Damage,Pawn P,name D)
{
 if(Damage<=0 || bArmorDestroyed || Role!=ROLE_Authority) return;
 ArmorHP=Max(0,ArmorHP-Damage);
 Log("HB2_ARMOR_DAMAGE type="$D$" amount="$Damage$" hp="$ArmorHP);
 if(ArmorHP==0) DestroyArmoredVehicle(P,D);
}
event TakeDamage(int Damage,Pawn EventInstigator,vector HitLocation,vector Momentum,name DamageType)
{
 if(!bArmorInitialized || bArmorDestroyed || Role!=ROLE_Authority || Damage<=0) return;
 if(EventInstigator!=None && (EventInstigator==CrushDriver || (ExternalSeat!=None && EventInstigator==ExternalSeat.Driver))) return;
 if(!ArmorAllowsDamage(DamageType,EventInstigator))
 {
  Log("HB2_ARMOR_IMMUNE type="$DamageType$" hp="$ArmorHP);
  return;
 }
 // Splash can hit several overlapping proxies in the same frame.
 if(ArmorLastDamageTime==Level.TimeSeconds && ArmorLastInstigator==EventInstigator
  && ArmorLastDamageType==DamageType && VSize(HitLocation-ArmorLastHit)<0.1)
 {
  if(Damage<=ArmorLastDamage) return;
  Damage-=ArmorLastDamage;
  ArmorLastDamage+=Damage;
 }
 else ArmorLastDamage=Damage;
 ArmorLastDamageTime=Level.TimeSeconds;
 ArmorLastInstigator=EventInstigator;
 ArmorLastDamageType=DamageType;
 ArmorLastHit=HitLocation;
 if(EventInstigator!=None && EventInstigator.IsA('Titan') && DamageType=='hacked')Damage=Clamp(int(float(Damage)*0.10+0.5),1,25);
 ApplyArmorDamage(Damage,EventInstigator,DamageType);
}
function DestroyArmoredVehicle(Pawn P,name D)
{
 local HB2Driver Driver;
 local PlayerPawn ExternalDriver;
 if(bArmorDestroyed)return;
 bArmorDestroyed=True;AmbientSound=None;MountEngineState=0;V182StopMixer();
 if(PawnCollisionManager!=None){PawnCollisionManager.Destroy();PawnCollisionManager=None;}
 Driver=CrushDriver;
 if(ExternalSeat!=None){ExternalDriver=ExternalSeat.Driver;ExternalSeat.Destroy();}
 SetCrushDriver(None);
 Spawn(class'SpriteBallExplosion',,,Location);
 Log("HB2_ARMOR_DESTROYED type="$D);
 if(Driver!=None)Driver.VehicleDestroyed(P,D,Location);
 if(ExternalDriver!=None){ExternalDriver.Health=0;ExternalDriver.Died(P,D,Location);}
 if(!bKeepWreck){bReady=False;Destroy();return;}
 LastGas=0;LastSteer=0;LastBrake=1;ImpulseUU(vect(0,0,45));
 Log("HB2_WRECK_COAST speed="$VSize(Velocity));
}
function TickWreck(float DT)
{
 local int I;
 local vector X,Y,Z;
 if(bWreckSettled || !bReady)return;
 WreckAge+=DT;LastGas=0;LastSteer=0;LastBrake=1;
 SimStep(DT);AmbientSound=None;GetAxes(Rotation,X,Y,Z);
 for(I=0;I<3;I++)if(ArmorTargets[I]!=None)ArmorTargets[I].SetLocation(Location+X*float(I-1)*FMax(0,ChassisHalfUU.X-ChassisHalfUU.Y*0.88));
 if(Level.NetMode!=NM_Standalone)NetPublishSnapshot();
 if(VSize(Velocity)<18 && (WheelContactCount>=2 || (Core!=None && Core.OutContacts>0)))WreckStillTime+=DT;else WreckStillTime=0;
 if(WreckStillTime>=0.8 || (WreckAge>12 && (WheelContactCount>=2 || (Core!=None && Core.OutContacts>0)) && VSize(Velocity)<100))
 {
  bWreckSettled=True;bReady=False;Velocity=vect(0,0,0);
  if(Core!=None){if(Level.NetMode!=NM_Standalone){NetNextSnapshot=0;NetPublishSnapshot();}Core.Destroy();Core=None;}
  for(I=0;I<3;I++)if(ArmorTargets[I]!=None){ArmorTargets[I].SetCollision(True,True,True);ArmorTargets[I].bProjTarget=False;}
  Log("HB2_WRECK_SETTLED age="$WreckAge$" loc="$Location);
 }
}
simulated function UpdateWreckVisual()
{
 local int I,N;
 local vector X,Y,Z,P;
 if(Level.NetMode==NM_DedicatedServer)return;
 if(!bWreckVisual)
 {
  bWreckVisual=True;WreckVisualStart=Level.TimeSeconds;
  if(Vis!=None){Vis.ScaleGlow=0.35;Vis.AmbientGlow=0;}
  if(VisNose!=None)VisNose.bHidden=True;
  if(VisTail!=None)VisTail.bHidden=True;
 }
 if(Level.TimeSeconds-WreckVisualStart>40 || Region.Zone.bWaterZone)
 {
  ClearWreckFX();return;
 }
 GetAxes(Rotation,X,Y,Z);
 N=2;if(WheelCount==6)N=3;
 for(I=0;I<N;I++)
 {
  P=Location+X*(float(I-1)*ChassisHalfUU.X*0.6)+Z*ChassisHalfUU.Z*0.7;
  if(WreckFire[I]==None)WreckFire[I]=Spawn(class'HB2WreckFire',Self,,P);
  if(WreckSmoke[I]==None)WreckSmoke[I]=Spawn(class'HB2WreckSmoke',Self,,P);
  if(WreckEmbers[I]==None)WreckEmbers[I]=Spawn(class'HB2WreckEmbers',Self,,P);
  if(WreckFire[I]!=None)WreckFire[I].SetLocation(P);
  if(WreckSmoke[I]!=None)WreckSmoke[I].SetLocation(P+vect(0,0,18));
  if(WreckEmbers[I]!=None)WreckEmbers[I].SetLocation(P);
 }
}
simulated function ClearWreckFX()
{
 local int I;
 for(I=0;I<3;I++)
 {
  if(WreckFire[I]!=None){WreckFire[I].Kill();WreckFire[I]=None;}
  if(WreckSmoke[I]!=None){WreckSmoke[I].Kill();WreckSmoke[I]=None;}
  if(WreckEmbers[I]!=None){WreckEmbers[I].Kill();WreckEmbers[I]=None;}
 }
}
function ApplyArmorHazard(float DT,int DamagePerSecond,bool bDestructive)
{
 local int Damage;
 if(DamagePerSecond<=0 && !bDestructive) return;
 ArmorHazardAccum+=DT*FMax(ArmorMaxHP*0.25,float(DamagePerSecond));
 Damage=int(ArmorHazardAccum);
 if(Damage>0)
 {
  ArmorHazardAccum-=Damage;
  ApplyArmorDamage(Damage,None,'VehicleHazard');
 }
}
function UpdateArmor(float DT)
{
 local int I,DPS;
 local float R,Offset;
 local vector X,Y,Z,P;
 local ZoneInfo A;
 local bool bHazard;
 if(Role!=ROLE_Authority || bArmorDestroyed) return;
 if(!bArmorInitialized)
 {
  bArmorInitialized=True;
  ArmorHP=ArmorMaxHP;
  Log("HB2_ARMOR_READY hp="$ArmorHP);
 }
 GetAxes(Rotation,X,Y,Z);
 R=ChassisHalfUU.Y*0.88;
 Offset=FMax(0,ChassisHalfUU.X-R);
 for(I=0;I<3;I++)
 {
  P=Location+X*(float(I-1)*Offset);
  if(ArmorTargets[I]==None)
  {
   ArmorTargets[I]=Spawn(class'HB2ArmorTarget',Self,,P);
   if(ArmorTargets[I]!=None)
   {
    ArmorTargets[I].Vehicle=Self;
    ArmorTargets[I].SetCollisionSize(R,ChassisHalfUU.Z*0.88);
    ArmorTargets[I].SetCollision(True,False,False);
   }
  }
  if(ArmorTargets[I]!=None) ArmorTargets[I].SetLocation(P);
 }
 P=Location-Z*(ChassisHalfUU.Z+4);
 if(ArmorProbe==None)
 {
  ArmorProbe=Spawn(class'HB2ArmorTarget',Self,,P);
  if(ArmorProbe!=None){ArmorProbe.bProbeOnly=True;ArmorProbe.bProjTarget=False;}
 }
 if(ArmorProbe!=None) ArmorProbe.SetLocation(P);
 for(I=0;I<5;I++)
 {
  A=None;
  if(I==0) A=Region.Zone;
  else if(I==4){if(ArmorProbe!=None) A=ArmorProbe.Region.Zone;}
  else if(ArmorTargets[I-1]!=None) A=ArmorTargets[I-1].Region.Zone;
  if(A!=None && A.bWaterZone && (A.bPainZone || A.bDestructive || A.DamagePerSec>0))
  {
   bHazard=True;
   DPS=Max(DPS,A.DamagePerSec);
  }
 }
 if(bHazard) ApplyArmorHazard(DT,DPS,True);
 else ArmorHazardAccum=0;
}
function ArmorSmokeTest()
{
 local Projectile R;
 local vector P;
 local int H;
 if(HB2TestGame(Level.Game)==None || !HB2TestGame(Level.Game).bArmorSmoke || ArmorTargets[1]==None || bArmorSmokeDone) return;
 if(ArmorTestStart==0) ArmorTestStart=Level.TimeSeconds;
 if(ArmorTestPhase==0 && Level.TimeSeconds-ArmorTestStart>0.6)
 {
  H=ArmorHP;
  TakeDamage(100,None,Location,vect(0,0,0),'corroded');
  TakeDamage(100,None,Location,vect(0,0,0),'stung');
  TakeDamage(100,None,Location,vect(0,0,0),'crushed');
  Log("HB2_ARMOR_TEST immune="$(ArmorHP==H));
  TakeDamage(100,None,Location,vect(0,0,0),'shot');
  Log("HB2_ARMOR_TEST bullet="$(ArmorHP==H-100));
  H=ArmorHP;
  ApplyArmorHazard(0.5,40,True);
  Log("HB2_ARMOR_TEST hazard="$(ArmorHP==H-ArmorMaxHP/8));
  ArmorTestHP=ArmorHP;
  P=ArmorTargets[1].Location+vect(0,0,180);
  R=Spawn(class'SkaarjProjectile',,,P,rot(-16384,0,0));
  if(R!=None) R.Velocity=vect(0,0,-800);
  ArmorTestPhase=1;
 }
 if(ArmorTestPhase==1 && Level.TimeSeconds-ArmorTestStart>1.3)
 {
  Log("HB2_ARMOR_TEST energyLive="$(ArmorHP<ArmorTestHP)$" hp="$ArmorHP);
  ArmorTestHP=ArmorHP;
  P=ArmorTargets[1].Location+vect(0,0,180);
  R=Spawn(class'TentacleProjectile',,,P,rot(-16384,0,0));
  if(R!=None) R.Velocity=vect(0,0,-800);
  ArmorTestPhase=2;
 }
 if(ArmorTestPhase==2 && Level.TimeSeconds-ArmorTestStart>2.0)
 {
  Log("HB2_ARMOR_TEST tentacleLive="$(ArmorHP==ArmorTestHP));
  P=ArmorTargets[1].Location+vect(0,0,150);
  R=Spawn(class'UnrealI.BigRock',,,P,rot(-16384,0,0));
  if(R!=None) R.Velocity=vect(0,0,-500);
  ArmorTestPhase=3;
 }
 if(ArmorTestPhase==3 && Level.TimeSeconds-ArmorTestStart>2.8)
 {
  Log("HB2_ARMOR_TEST rockImmune="$(ArmorHP==ArmorTestHP)$" stepFail="$StepFailureCount);
  bArmorSmokeDone=True;
  ApplyArmorHazard(10,40,True);
 }
}
function ClearArmor()
{
 local int I;
 for(I=0;I<3;I++) if(ArmorTargets[I]!=None) ArmorTargets[I].Destroy();
 if(ArmorProbe!=None) ArmorProbe.Destroy();
}

simulated event Destroyed()
{
 local int i;
 
 if(PawnCollisionManager!=None){PawnCollisionManager.Destroy();PawnCollisionManager=None;}
 ClearWreckFX();
 if(Role!=ROLE_Authority){DestroyVisualWheels();if(Vis!=None)Vis.Destroy();Super.Destroyed();return;}
 if(ExternalSeat!=None)ExternalSeat.Destroy();
 ClearArmor();
	CrushDriver = None;
	Instigator = None;
	DestroyVisualWheels();
	if (Vis != None) Vis.Destroy();
	if (VisNose != None) VisNose.Destroy();
	if (VisTail != None) VisTail.Destroy();
	Vis = None;
	VisNose = None;
	VisTail = None;
	for (i = 0; i < WheelCount; ++i)
		VisWheels[i] = None;
	Super.Destroyed();
}

function PumpPhysics(float OuterDt, float Duration)
{
	local int n, i;
	if (OuterDt <= 0 || Duration <= 0)
		return;
	n = int(Duration / OuterDt + 0.5);
	if (n < 1)
		n = 1;
	for (i = 0; i < n; ++i)
		SimStep(OuterDt);
}

function ImpulseUU(vector DeltaVelUU)
{
	PendingImpulseUU = PendingImpulseUU + DeltaVelUU;
	Log("HB2_IMPULSE pending="$PendingImpulseUU$" (delta="$DeltaVelUU$")");
}

// Manual drive: W/S forward accel, A/D yaw rate (default) or strafe_diag (P0 probe).
function ApplyDriverInput(float Gas, float Steer, float Brake, float DT)
{
	local float TargetOmegaZ, DeltaOmegaZ;
	local float ControlDT, ControlRate, MaxDeltaOmega;
	local bool bNeutralSteer;

	if (Role!=ROLE_Authority || !bReady || Core == None || DT <= 0)
		return;
	// Automated gates must not inherit live keyboard state. Manual
	// suspension driving remains available when neither gate option is set.
	if (HB2TestGame(Level.Game) != None
		&& (HB2TestGame(Level.Game).bP0
			|| HB2TestGame(Level.Game).bP1
			|| HB2TestGame(Level.Game).bP2
			|| HB2TestGame(Level.Game).bP21
			|| HB2TestGame(Level.Game).bP22
			|| HB2TestGame(Level.Game).bP23
			|| HB2TestGame(Level.Game).bP24
			|| HB2TestGame(Level.Game).bP25a
			|| HB2TestGame(Level.Game).bPSpire))
		return;

	LastGas = Gas;
	LastSteer = Steer;
	LastBrake = Brake;
	bDriverActive = (Abs(Gas) > 0.05 || Abs(Steer) > 0.05 || Brake > 0.05);

	if (ControlProfile == "p2_tires")
	{
		LastYawTargetRadps = 0;
		LastYawCorrectionRadps = 0;
		LastYawControlDt = 0;
		return;
	}

	if (SteerMode == "yaw" || SteerMode == "")
	{
		// This temporary pre-tire controller requests angular momentum only via
		// the existing equal/opposite impulse couple. It never writes Core state.
		// Neutral steering is an explicit zero-yaw-rate target, so releasing A/D
		// removes residual spin instead of leaving it to weak global damping.
		ControlDT = FClamp(DT, 0.0, DriverMaxControlDt);
		bNeutralSteer = Abs(Steer) <= 0.05;
		if (bNeutralSteer)
			TargetOmegaZ = 0.0;
		else
			TargetOmegaZ = FClamp(Steer, -1.0, 1.0) * DriverMaxYawRateRadps;

		if (bNeutralSteer)
			ControlRate = DriverYawNeutralRateRadps2;
		else if (Core.OutAngZ_radps * TargetOmegaZ < -0.001)
			ControlRate = DriverYawReverseRateRadps2;
		else if (Abs(TargetOmegaZ) + 0.001 < Abs(Core.OutAngZ_radps))
			ControlRate = DriverYawNeutralRateRadps2;
		else
			ControlRate = DriverYawRiseRateRadps2;

		DeltaOmegaZ = TargetOmegaZ - Core.OutAngZ_radps;
		MaxDeltaOmega = ControlRate * ControlDT;
		DeltaOmegaZ = FClamp(DeltaOmegaZ, -MaxDeltaOmega, MaxDeltaOmega);
		LastYawTargetRadps = TargetOmegaZ;
		LastYawCorrectionRadps = DeltaOmegaZ;
		LastYawControlDt = ControlDT;
		if (Abs(DeltaOmegaZ) > 0.001 && !ApplyYawImpulseCouple(DeltaOmegaZ))
			Warn("HB2_STEER FAIL yaw couple deltaOmega="$DeltaOmegaZ);

		if (bDiagnosticLog && Level.TimeSeconds >= NextYawControlLogTime
			&& (!bNeutralSteer || Abs(Core.OutAngZ_radps) > 0.02))
		{
			NextYawControlLogTime = Level.TimeSeconds + 0.25;
			Log("HB2_YAW t="$Level.TimeSeconds$" steer="$Steer
				$" target="$TargetOmegaZ$" omegaZ="$Core.OutAngZ_radps
				$" correction="$DeltaOmegaZ$" rate="$ControlRate
				$" controlDt="$ControlDT$" neutral="$bNeutralSteer);
		}
	}

	// Gas, Space, rolling and aero run in SimStep at FixedDt.
}

simulated function NetMakeVisualLocal()
{
 local int i;
 if(Vis!=None)Vis.RemoteRole=ROLE_None;
 if(VisNose!=None)VisNose.RemoteRole=ROLE_None;
 if(VisTail!=None)VisTail.RemoteRole=ROLE_None;
 for(i=0;i<WheelCount;i++)if(VisWheels[i]!=None)VisWheels[i].RemoteRole=ROLE_None;
}
function NetPublishSnapshot()
{
 local int i;
 if(Core==None || Level.TimeSeconds<NetNextSnapshot)return;
 NetNextSnapshot=Level.TimeSeconds+0.05;
 NetPosition=Location;NetVelocity=Velocity;NetOrientation=Rotation;
 NetAngX=Core.OutAngX_radps;NetAngY=Core.OutAngY_radps;NetAngZ=Core.OutAngZ_radps;
 NetQuatW=Core.OutQuatW;NetQuatX=Core.OutQuatX;NetQuatY=Core.OutQuatY;NetQuatZ=Core.OutQuatZ;
 NetSteerRad=EffectiveSteerRad();
 for(i=0;i<WheelCount;i++){NetWheelLength[i]=LastWheelLengthUU[i];NetWheelSpin[i]=WheelSpinRad[i];}
 if(ExternalSeat!=None)NetInputAck=ExternalSeat.LastAccepted;
 else if(CrushDriver!=None)NetInputAck=CrushDriver.NetLastAccepted;
 NetSnapshotTime=Level.TimeSeconds;NetSnapshotSeq++;
}
simulated function NetRememberFrame()
{
 local int I,J;
 if(NetSnapshotSeq<=NetLastRendered)return;
 NetLastRendered=NetSnapshotSeq;
 J=NetFrameHead;
 NetFrames[J].Seq=NetSnapshotSeq;NetFrames[J].Ack=NetInputAck;
 NetFrames[J].Stamp=NetSnapshotTime;
 NetFrames[J].Pos=NetPosition;NetFrames[J].Vel=NetVelocity;
 NetFrames[J].QW=NetQuatW;
 NetFrames[J].Q.X=NetQuatX;NetFrames[J].Q.Y=NetQuatY;NetFrames[J].Q.Z=NetQuatZ;
 NetFrames[J].Steer=NetSteerRad;
 for(I=0;I<WheelCount;I++){NetFrames[J].Length[I]=NetWheelLength[I];NetFrames[J].Spin[I]=NetWheelSpin[I];}
 NetFrameHead=(J+1)%8;NetFrameCount=Min(8,NetFrameCount+1);
 NetLastArrival=Level.TimeSeconds;
 if(NetFrameCount==1 || Abs(NetPlayback-NetSnapshotTime)>0.5)NetPlayback=NetSnapshotTime-0.1;
}
simulated function NetRenderFrame(float DT)
{
 local int I,A,B,J,Newest,Oldest;
 local float T,Span,Age,Alpha,TargetTime;
 local vector Pos,Vel,Offset;
 local rotator R;
 if(NetFrameCount==0)return;
 Newest=(NetFrameHead+7)%8;Oldest=(NetFrameHead+8-NetFrameCount)%8;
 A=Oldest;B=A;
 TargetTime=NetFrames[Newest].Stamp-0.1+FClamp(Level.TimeSeconds-NetLastArrival,0,0.12);
 NetPlayback+=FClamp(DT,0,0.1)*FClamp(1+(TargetTime-NetPlayback)*4,0.5,1.5);

 NetPlayback=FClamp(NetPlayback,NetFrames[Oldest].Stamp,NetFrames[Newest].Stamp+0.12);
 for(I=0;I<NetFrameCount;I++)
 {
  J=(Oldest+I)%8;
  if(NetFrames[J].Stamp<=NetPlayback){A=J;B=J;}
  else{B=J;break;}
 }
 Span=NetFrames[B].Stamp-NetFrames[A].Stamp;
 if(Span>0.001)T=FClamp((NetPlayback-NetFrames[A].Stamp)/Span,0,1);
 Pos=NetFrames[A].Pos+(NetFrames[B].Pos-NetFrames[A].Pos)*T;
 Vel=NetFrames[A].Vel+(NetFrames[B].Vel-NetFrames[A].Vel)*T;
 R=class'HB2NetMath'.static.BlendQuat(NetFrames[A].QW,NetFrames[A].Q,NetFrames[B].QW,NetFrames[B].Q,T);
 Age=FClamp(NetPlayback-NetFrames[Newest].Stamp,0,0.12);
 if(A==Newest && Age>0)Pos+=class'HB2NetMath'.static.PredictOffset(Vel,R,0,0,Age);
 if(bNetOwnerPrediction)
 {
  Age=FClamp(Level.TimeSeconds-NetLastArrival+0.05,0,0.12);
  Pos=NetFrames[Newest].Pos;Vel=NetFrames[Newest].Vel;
  R=class'HB2NetMath'.static.BlendQuat(NetFrames[Newest].QW,NetFrames[Newest].Q,NetFrames[Newest].QW,NetFrames[Newest].Q,0);
  if(NetLocalSeq>NetFrames[Newest].Ack)Offset=class'HB2NetMath'.static.PredictOffset(Vel,R,NetLocalGas,NetLocalBrake,Age);
  else Offset=class'HB2NetMath'.static.PredictOffset(Vel,R,0,0,Age);
  Pos+=Offset;

  if(NetLocalSeq>NetFrames[Newest].Ack)R.Yaw+=int(NetLocalSteer*Age*2000);
  A=Newest;B=Newest;T=0;
 }
 if(!bNetRenderInitialized || VSize(Pos-Location)>256)
 {SetLocation(Pos);SetRotation(R);bNetRenderInitialized=True;}
 else if(bNetOwnerPrediction)
 {
  Alpha=FClamp(DT*16,0,1);
  NetCorrection=Pos-Location;
  SetLocation(Location+NetCorrection*Alpha);
  R.Yaw=Rotation.Yaw+int(class'HB2NetMath'.static.AngleDelta(R.Yaw,Rotation.Yaw,65536)*Alpha);
  R.Pitch=Rotation.Pitch+int(class'HB2NetMath'.static.AngleDelta(R.Pitch,Rotation.Pitch,65536)*Alpha);
  R.Roll=Rotation.Roll+int(class'HB2NetMath'.static.AngleDelta(R.Roll,Rotation.Roll,65536)*Alpha);
  SetRotation(R);
 }
 else {SetLocation(Pos);SetRotation(R);}
 Velocity=Vel;
 NetRenderedSteer=NetFrames[A].Steer+(NetFrames[B].Steer-NetFrames[A].Steer)*T;
 for(I=0;I<WheelCount;I++)
 {
  LastWheelLengthUU[I]=NetFrames[A].Length[I]+(NetFrames[B].Length[I]-NetFrames[A].Length[I])*T;
  WheelSpinRad[I]=NetFrames[A].Spin[I]+class'HB2NetMath'.static.AngleDelta(NetFrames[B].Spin[I],NetFrames[A].Spin[I],6.2831853)*T;
 }
}



simulated function NetProxyTick(float DT)
{
 if(NetSnapshotSeq<=0)return;
 if(!bNetVisualReady)
 {
  if(ChassisProfile=="legacy_cube")ApplyLegacyCubeProfile();
  else if(WheelCount==6)ApplySixWheelProfile();
  else ApplyP15VehicleProfile();
  Vis=Spawn(class'HB2Vis',Self,,NetPosition,NetOrientation);
  if(Vis==None)return;

  Vis.ApplyChassisVisual(ChassisHalfUU,ChassisProfile);
  bVisualWheelsEnabled=(ChassisProfile=="p15_vehicle");
  SpawnVisualWheels();NetMakeVisualLocal();bNetVisualReady=True;
  Log("HB2_NET proxy visual ready "$Self$" core="$Core);
 }
 NetRememberFrame();
 NetRenderFrame(DT);
 UpdateChassisVisuals();
}



defaultproperties
{
 DriverSeatOffsetUU=(X=0,Y=0,Z=-8)
 bKeepWreck=True
 ArmorMaxHP=1200
 WheelCount=4
	DrawType=DT_Sprite
	Texture=Texture'Engine.S_Actor'
	bHidden=False
	bStatic=False
	bMovable=True
	bNoDelete=False
	Physics=PHYS_None
	bCollideWorld=False
	bCollideActors=False
	bBlockActors=False
	bBlockPlayers=False
	CollisionRadius=24
	CollisionHeight=24
	MassKg=200
	HalfExtentUU=24
	ChassisHalfUU=(X=24.000,Y=24.000,Z=24.000)
	ChassisProfile="legacy_cube"
	FaceNeighborSepUU=24
	bDrawChassisDebug=False
 bV10Profile=True
 bV111LocalBSPDepth=False
 bV121FiniteManifold=False
 bV13Diagnostic=True
 bV131ConvexAudit=True
 bV132MotionAudit=True
 bV137VisualTravel=True
 bV143Steering=False
 bV143Downhill=False
 bV141MoverGuard=False
 bV141WarmStart=False
 bV14Jounce=False
 bV14Ackermann=False
 bV14Relaxation=False
 bV137Steer=False
 bV134Guard=True
 bV135WheelAudit=True
 bV136Recovery=True
 bV125ActiveDrive=True
 bV125TractionRecovery=False
 bV125FrontGrip=False
 bV125SteerEnvelope=False
 bV122Recovery=False
 bV123WheelGeometry=False
 bV112BSPWheelObstacle=False
 bV113WheelRecovery=False
 bV114LandingDamping=False
 bV101BSPGuard=True
	Restitution=0.0
	Friction=0.55
	SteerMode="yaw"
	bVisualWheelsEnabled=True
	ControlProfile="p1_direct"
	TireMu=1.150
	SoundPitch=64
	SoundVolume=150
	SoundRadius=96
	bTorque4WDEnabled=True
	EnginePeakTorqueNm=490.0
	EngineIdleRPM=850.0
	EngineRedlineRPM=3300.0
	FinalDriveRatio=5.200
	GearRatio1=7.100
	GearRatio2=5.000
	GearRatio3=3.800
	GearRatio4=3.000
	ReverseGearRatio=5.400
	MaxRoadSpeedMps=13.8889
 bRetarderEnabled=True
 RetarderGain=2.0
 RetarderMaxDecelMps2=4.0
 RetarderDeadbandMps=0.15
	TransmissionEfficiency=0.840
	WheelInertiaKgM2=14.000
	WheelSlipStiffnessNspm=1400.0
	WheelBearingDampingNms=1.250
	WheelBrakeTorqueNm=2100.0
	bPawnCrushEnabled=True
 bCarcassCrushEnabled=True
 CarcassCrushMinMps=0.5
 CarcassCrushInstantMps=3.0
 CarcassCrushDPS=150.0
 bPawnBlockingEnabled=True
 bPawnSolverContactsEnabled=True
 bWheelPawnContactEnabled=True
 bUnderbodyCrushEnabled=True
 PawnSolverMinMass=250
 WheelCrushDPS=100
 UnderbodyCrushDPS=60
 UnderbodyDepthUU=38
	CrushEnterMps=1.100
	CrushRefMps=5.000
	CrushDamageAtRef=300.0
	CrushDamageMaxMult=2.000
	CrushCooldownSec=0.350
	CrushSearchPaddingUU=12.0
	bAntiRollEnabled=True
	FrontAntiRollNpm=9500.0
	RearAntiRollNpm=7500.0
	AntiRollDampingNs=1500.0
	AntiRollMaxForceN=3500.0
	bWheelObstacleContactsEnabled=True
	bSampleMeshBelly=True
	bMeshBellySkidFriction=True
	MaxSteerRad=0.480
	TireLateralSlipCoeff=6.000
	MaxCorneringAccelMps2=4.500
	HighSpeedCorneringAccelMps2=6.400
	TireContactRiseTime=0.080
	DriverMaxYawRateRadps=1.600
	DriverYawRiseRateRadps2=2.800
	DriverYawNeutralRateRadps2=4.500
	DriverYawReverseRateRadps2=5.500
	DriverMaxControlDt=0.050
	bSuspensionEnabled=True
	SuspensionAttachmentUU(0)=(X=28.875,Y=-19.950,Z=-10.500)
	SuspensionAttachmentUU(1)=(X=28.875,Y=19.950,Z=-10.500)
	SuspensionAttachmentUU(2)=(X=-28.875,Y=-19.950,Z=-10.500)
	SuspensionAttachmentUU(3)=(X=-28.875,Y=19.950,Z=-10.500)
	SuspensionAxisBody(0)=(Z=-1.000)
	SuspensionAxisBody(1)=(Z=-1.000)
	SuspensionAxisBody(2)=(Z=-1.000)
	SuspensionAxisBody(3)=(Z=-1.000)
	SuspensionRestUU(0)=28.875
	SuspensionRestUU(1)=28.875
	SuspensionRestUU(2)=28.875
	SuspensionRestUU(3)=28.875
	SuspensionMinUU(0)=7.875
	SuspensionMinUU(1)=7.875
	SuspensionMinUU(2)=7.875
	SuspensionMinUU(3)=7.875
	SuspensionMaxUU(0)=36.750
	SuspensionMaxUU(1)=36.750
	SuspensionMaxUU(2)=36.750
	SuspensionMaxUU(3)=36.750
	WheelRadiusUU(0)=11.550
	WheelRadiusUU(1)=11.550
	WheelRadiusUU(2)=11.550
	WheelRadiusUU(3)=11.550
	SuspensionSpringNpm(0)=3000.000
	SuspensionSpringNpm(1)=3000.000
	SuspensionSpringNpm(2)=3000.000
	SuspensionSpringNpm(3)=3000.000
	SuspensionDamperCompressionNspm(0)=700.000
	SuspensionDamperCompressionNspm(1)=700.000
	SuspensionDamperCompressionNspm(2)=700.000
	SuspensionDamperCompressionNspm(3)=700.000
	SuspensionDamperReboundNspm(0)=900.000
	SuspensionDamperReboundNspm(1)=900.000
	SuspensionDamperReboundNspm(2)=900.000
	SuspensionDamperReboundNspm(3)=900.000
	SuspensionBumpStopNpm(0)=30000.000
	SuspensionBumpStopNpm(1)=30000.000
	SuspensionBumpStopNpm(2)=30000.000
	SuspensionBumpStopNpm(3)=30000.000
	SuspensionMinNormalAlignment(0)=0.200
	SuspensionMinNormalAlignment(1)=0.200
	SuspensionMinNormalAlignment(2)=0.200
	SuspensionMinNormalAlignment(3)=0.200
	bCoastResistanceEnabled=True
	RollingResistanceCoeff=0.055
	AeroDragNsp2=0.300
	EngineBrakeLoadCoeff=0.040
	SpaceBrakeLoadCoeff=0.450
	CoastSpeedDeadzoneMps=0.080
	DriverAccelMps2=4.500
	bDieselDriveCurve=True
	bLevelRestHoldEnabled=True
	DieselLaunchAccelMps2=6.000
	DieselMaxSpeedMps=25.000
	DriverAccelFadeSpeedMps=18.000
	DriverAccelMinFrac=0.350
	bDiagnosticLog=True
	DiagnosticInterval=0.5
	RemoteRole=ROLE_SimulatedProxy
 NetUpdateFrequency=20.0
	bAlwaysRelevant=True
}

















