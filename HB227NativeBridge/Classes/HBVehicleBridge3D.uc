//=============================================================================
// HBVehicleBridge3D — UnrealScript ↔ HBVehicleCore3D (metres/kg/s).
// Keeps HBVehicleBridge (2D) untouched. No PhysX.
//=============================================================================
class HBVehicleBridge3D expands Info
	native
	NoUserCreate;

var pointer<BYTE*> NativeRuntime;

var float OutPosX_m, OutPosY_m, OutPosZ_m;
var float OutVelX_mps, OutVelY_mps, OutVelZ_mps;
var float OutYaw_rad, OutPitch_rad, OutRoll_rad;
var float OutQuatW, OutQuatX, OutQuatY, OutQuatZ;
var float OutAngX_radps, OutAngY_radps, OutAngZ_radps;
var float OutSpeed_mps;
var float OutContacts;
var float OutUniqueContacts;
var float OutSolverIterations;
var float OutAngularSpeed_radps;
var float OutMaxPen_m;
var float OutOverload;
var bool  bReady;
// Appended in P0.6 so legacy field offsets remain stable; NativeInit requires 2.
var float OutAPIVersion;
// P1 per-wheel telemetry. Kept as explicit scalars for stable 227k native layout.
var float OutWheel0Length_m, OutWheel0Compression_m, OutWheel0Spring_N;
var float OutWheel0Damper_N, OutWheel0NormalLoad_N, OutWheel0Status;
var float OutWheel1Length_m, OutWheel1Compression_m, OutWheel1Spring_N;
var float OutWheel1Damper_N, OutWheel1NormalLoad_N, OutWheel1Status;
var float OutWheel2Length_m, OutWheel2Compression_m, OutWheel2Spring_N;
var float OutWheel2Damper_N, OutWheel2NormalLoad_N, OutWheel2Status;
var float OutWheel3Length_m, OutWheel3Compression_m, OutWheel3Spring_N;
var float OutWheel3Damper_N, OutWheel3NormalLoad_N, OutWheel3Status;
var float OutWheel4Length_m, OutWheel4Compression_m, OutWheel4Spring_N;
var float OutWheel4Damper_N, OutWheel4NormalLoad_N, OutWheel4Status;
var float OutWheel5Length_m, OutWheel5Compression_m, OutWheel5Spring_N;
var float OutWheel5Damper_N, OutWheel5NormalLoad_N, OutWheel5Status;

native final function bool NativeInit(float MassKg, float HalfX_m, float HalfY_m, float HalfZ_m);
native final function NativeReset();
native final function NativeSetGravity(float Gx, float Gy, float Gz);
native final function NativeSetState(
	float Px, float Py, float Pz,
	float Vx, float Vy, float Vz,
	float Yaw, float Pitch, float Roll);
native final function bool NativeSetRigidState(
	float Px, float Py, float Pz,
	float Vx, float Vy, float Vz,
	float Qw, float Qx, float Qy, float Qz,
	float Wx, float Wy, float Wz);
native final function NativeClearContacts();
native final function NativeAddContact(
	float Nx, float Ny, float Nz,
	float Penetration_m, float Restitution, float Friction);
native final function NativeAddContactAtPoint(
	float Px, float Py, float Pz,
	float Nx, float Ny, float Nz,
	float Penetration_m, float Restitution, float Friction,
	float SurfaceVx_mps, float SurfaceVy_mps, float SurfaceVz_mps,
	int FeatureId);
native final function bool NativeApplyImpulseAtPoint(
	float Jx_Ns, float Jy_Ns, float Jz_Ns,
	float Px_m, float Py_m, float Pz_m);
native final function bool NativeStep(float DeltaSeconds);
native final function bool NativeConfigureSuspensionPoint(
	int WheelIndex,
	float Ax_m, float Ay_m, float Az_m,
	float AxisXDown, float AxisYDown, float AxisZDown,
	float RestLength_m, float MinLength_m, float MaxLength_m,
	float Spring_Npm, float DamperCompression_Nspm,
	float DamperRebound_Nspm, float BumpStop_Npm,
	float MinNormalAlignment);
native final function NativeClearSuspensionHits();
native final function bool NativeSetSuspensionHit(
	int WheelIndex, int ContactActive, float Length_m,
	float PointX_m, float PointY_m, float PointZ_m,
	float Nx, float Ny, float Nz,
	float SurfaceVx_mps, float SurfaceVy_mps, float SurfaceVz_mps,
	int FeatureId);
native final function bool NativePrepareSuspension();
native final function V14SetJounce(bool Enable,int Wheels);
native final function float V14Ack(float Angle,float Base,float Lateral,float Blend);
native final function float V14Relax(float Old,float Target,float Speed,float DT);
native final function bool NativeStepSuspended(float DeltaSeconds);
native final function float NativeV12Depth(vector LocalPoint,vector LocalNormal,vector HalfExtent,float MaxDepth);
native final function float NativeV12WheelLength(vector Delta,vector Down,vector Normal,float Radius,float MaxLength);
native final function float NativeV125LongForce(float Fx,float VLong,float Gas,float Brake,float Limit);
native final function vector NativeV13Audit();
native final function vector NativeV131Audit();
native final function vector NativeV132Audit();
native final function vector NativeV133Probe(vector A,vector B);
native final function vector V141MoverProbe(Mover M,vector A,vector B,vector Half);
native final function vector V141MoverGuard(bool Apply);
native final function vector V142MeshSocket(Actor Part,int TextureIndex,int Side,bool Tip);
native final function bool V152WheelRays(Actor Context,vector Attach,vector RayDelta,vector LongDir,vector Axle,vector GroundMove,float Radius,int Count,out array<Actor> Hits,out array<vector> Points,out array<vector> Normals);
native final function vector V153WheelProbe(Actor Context,vector Center,vector RollDir,vector Up,float RadiusUU,float HalfWidthUU,out vector Contacts,out vector Details,Actor Filter);
native final function vector V154ActiveStep(Actor Context,float DT,int WheelCount,out array<vector> Specs,out array<vector> Lengths,out array<vector> SupportNormals,int ArchMode);
native final function vector V154ActiveStats(int Kind);
native final function V158RecordRows(bool Enable);
native final function int V158ReadRows(out array<vector> Data);
native final function int V159ReadImpulses(out array<vector> Data);
native final function int V159ReadLegacy(out array<vector> Data);
native final function V159Enable(bool Enable);
native final function V160Enable(bool Enable);
native final function int V160ProbeGeometry(Actor Context,Actor Owner,vector Center,vector Ground,float RadiusUU,bool Enable,out array<vector> Data);
native final function vector V160LegacyReplay(vector Point,vector N,float DepthUU,float Mu,int Feature);
native final function V160SetPassLimit(int Passes);
native final function vector V160Stats(int Kind);
native final function bool V171Step(float DT,int Count,out array<vector> Specs,out array<vector> Controls,out array<vector> History,out array<vector> Results,vector ProposedUU,bool AuditCCD);
native final function vector V160Face(Actor Context,vector Point,vector N);
native final function vector V160InspectTriangle(Actor Owner,int Node,vector Point,vector Radial);
native final function vector V159Stats(int Kind);
native final function bool V159Seed(int Count,out array<vector> History);
native final function int V159ProbeSphere(Actor Context,vector Center,float RadiusUU,bool Enable,out array<vector> Data);
native final function int V159Inspect(Actor Context,int Node,vector Point,vector Radial,float DistanceUU,out array<vector> Data);
native final function V154SpatialEnable(bool Enable);
native final function vector V154HullStep(Actor Context,bool Recover,bool CCD);
native final function vector V154WheelCCD(Actor Context,float DT,int WheelCount,out array<vector> Specs,out array<vector> Lengths);
native final function vector V152Stats();
native final function V151BeginStep();
native final function V151Observe(vector Start,vector End,vector Extent,int Flags,bool bActors,int Kind,int Phase,Actor Hit,vector HitLoc,vector HitNorm);
native final function vector V151Stats(int Kind);
native final function float V15Clock();
native final function V15ProfileEnable(bool Enable);
native final function vector V15NativeStats(int Kind);
native final function vector V141ManifoldStats();
native final function bool V141StepSuspended(float DeltaSeconds,bool WarmStart);
native final function vector V141MoverBounds(Mover M,bool MaxSide);
native final function vector NativeV134Guard(bool bApply);
native final function vector NativeV135Wheel(vector LocalCenter,float Radius,float HalfWidth,float Steer);
native final function vector NativeV135Sweep(vector LocalStart,vector LocalEnd,float Radius,float HalfWidth,float SteerStart,float SteerEnd);
native final function bool NativeV136Recovery(bool bGrounded,bool bAirborne,bool bApply);
native final function NativeV136Forget();
native final function vector NativeV132Probe(vector StartUU,vector EndUU,vector HalfUU);
native final function vector NativeV131Probe(vector CenterUU,vector HalfUU);
native final function vector NativeV13Probe(vector StartUU,vector EndUU,vector HalfUU);
native final function float NativeV125TractionScale(float Slip,float SignedRoad,float Demand);
native final function vector NativeV125Friction(vector ForceCap,float Priority);
native final function float NativeV125Steer(float Speed,float Wheelbase,float MaxAngle,float LowAccel,float HighAccel,float Gain);

cpptext
{
	void Destroy();
}

defaultproperties
{
	bHidden=True
	bReady=False
}
