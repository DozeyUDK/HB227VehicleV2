//=============================================================================
// HB2Driver — spawn + follow body (pattern from Raycast backup Driver).
//=============================================================================
class HB2Driver expands PlayerPawn;

var HB2Body Body;
var HB2Input DriveIX;
var bool bEntered;
var bool bBulldogOrbit;
var float BulldogViewYaw,BulldogViewPitch;
var float BulldogNextSend;
var bool bMountHidden,bMountBehind,bMountCollide,bMountBlock,bMountBlockPlayers,bMountWorld;
var() bool bInvertThrottleAxis;
var() bool bInvertSteerAxis;

// P1.1 authoritative chase camera. Yaw is stored as a float in Unreal
// rotator units so smoothing does not quantize each frame.
var() bool bV115CameraCollision,bV124CameraOcclusion;
var() float CameraDistanceUU;
var() float CameraHeightUU;
var() float CameraTargetHeightUU;
var() float CameraYawFollowRate;
var() float CameraMaxYawRateUU;
var() float CameraTargetFollowRate;
var() float CameraCollisionReleaseRate;
var() float CameraCollisionPaddingUU;
var() float CameraCollisionHoldSeconds;
var() float CameraMinArmUU;
var() float CameraTeleportDistanceUU;
var bool bCameraInitialized;
var float CameraYawUU;
var float CameraArmUU;
var float CameraLastUpdateTime;
var float CameraCollisionHoldUntil;
var float NextCameraLogTime;
var vector CameraTargetUU;
var vector CameraLastBodyLocation;
var vector V154CameraLastSafe;var bool bV154CameraHasSafe;

var int NetSendSeq,NetLastAccepted;
var float NetNextSend,NetLastInputTime,NetGas,NetSteer,NetBrake;
var bool bNetClientAttached;
replication
{
 reliable if(Role==ROLE_Authority && bNetOwner) Body,bEntered;
 unreliable if(Role<ROLE_Authority) ServerVehicleInput;
}
function ServerBulldogAim(int Yaw,int Pitch,bool bShoot)
{}
simulated function rotator MakeBulldogRotation(int Yaw,int Pitch)
{
 local rotator R;
 R.Yaw=Yaw;R.Pitch=Pitch;return R;
}
exec function BulldogLights()
{}
event PlayerInput(float DT)
{ Super.PlayerInput(DT); }
simulated function CalcBulldogView(out vector C,out rotator R)
{ CalcBodyCamera(C,R); }

simulated function SubmitVehicleInput(float Gas,float Steer,float Brake,float DT)
{
 if(Body==None || !bEntered)return;
 if(Level.NetMode==NM_Standalone){Body.ApplyDriverInput(Gas,Steer,Brake,DT);return;}
 if(Level.NetMode==NM_Client){Body.bNetOwnerPrediction=True;Body.NetLocalGas=Gas;Body.NetLocalSteer=Steer;Body.NetLocalBrake=Brake;}
 if(Level.TimeSeconds<NetNextSend)return;
 NetNextSend=Level.TimeSeconds+0.033333;
 NetSendSeq++;
 if(Level.NetMode==NM_Client)Body.NetLocalSeq=NetSendSeq;
 ServerVehicleInput(NetSendSeq,Gas,Steer,Brake);
}
function ServerVehicleInput(int Seq,float Gas,float Steer,float Brake)
{
 if(Role!=ROLE_Authority || !bEntered || Body==None || Body.CrushDriver!=Self || Seq<=NetLastAccepted || Health<=0)return;
 if(NetLastAccepted>0 && Level.TimeSeconds-NetLastInputTime<0.015)return;
 NetLastAccepted=Seq;NetLastInputTime=Level.TimeSeconds;
 NetGas=FClamp(Gas,-1,1);NetSteer=FClamp(Steer,-1,1);NetBrake=FClamp(Brake,0,1);
}
function NetApplyInput(float DT)
{
 if(Role!=ROLE_Authority || Body==None || Body.CrushDriver!=Self || !bEntered)return;
 if(NetLastAccepted==0 || Level.TimeSeconds-NetLastInputTime>0.25){NetGas=0;NetSteer=0;NetBrake=1;}

 Body.ApplyDriverInput(NetGas,NetSteer,NetBrake,DT);
 SetLocation(Body.DriverSeatLocation());
}
simulated function NetAttachClient()
{
 if(bNetClientAttached || Body==None || !bEntered || Level.NetMode!=NM_Client || Player==None)return;

 SetPhysics(PHYS_None);SetCollision(False,False,False);bCollideWorld=False;
 bHidden=True;bBehindView=True;
 DriveIX=HB2Input(AddInteraction(class'HB2Input',True));
 if(DriveIX==None)return;
 DriveIX.AttachToBody(Body,Self);bNetClientAttached=True;
 GotoState('HBNetDriving');
 Log("HB2_NET client attached "$Body);
}



function PostBeginPlay()
{
	Super.PostBeginPlay();
 if(Role!=ROLE_Authority)return;
	SetTimer(0.25, True);
}

function Timer()
{
	if (Body == None)
		FindOrSpawnBody();
	if(ManualMountMode()){SetTimer(0,False);Body=None;return;}
 if (Body != None && !bEntered)
		EnterBody();
}

function bool TryFloorSpawn(vector ProbeXY, out vector SpawnLoc)
{
	local vector Start, End, HitLoc, HitNorm, Delta;
	local Actor Hit;

	Start = ProbeXY + vect(0,0,280);
	End = ProbeXY - vect(0,0,500);
	Hit = Trace(HitLoc, HitNorm, End, Start, False);
	if (Hit == None)
		return False;
	if (HitNorm.Z <= 0.7)
		return False;
	Delta = HitLoc - ProbeXY;
	Delta.Z = 0;
	if (VSize(Delta) > 250)
		return False;
	SpawnLoc = HitLoc + HitNorm * 90;
	return True;
}

function FindOrSpawnBody()
{
	local HB2Body B;
	local vector SpawnLoc, Fwd, Probe;
	local rotator SpawnRot;
	local int i;
	local float Dist;
	local string Path;

	if(Level.NetMode==NM_Standalone) foreach AllActors(class'HB2Body', B)
	{
		Body = B;
		return;
	}

	Fwd = vector(Rotation);
	Fwd.Z = 0;
	if (VSize(Fwd) < 0.1)
		Fwd = vect(1,0,0);
	else
		Fwd = Normal(Fwd);

	SpawnLoc = vect(0,0,0);
	Path = "none";
	for (i = 0; i < 4; ++i)
	{
		if (i == 0) Dist = 280;
		else if (i == 1) Dist = 160;
		else if (i == 2) Dist = 80;
		else Dist = 0;
		Probe = Location + Fwd * Dist;
		Probe.Z = Location.Z;
		if (TryFloorSpawn(Probe, SpawnLoc))
		{
			Path = "floor";
			break;
		}
	}
	if (Path == "none")
	{
		SpawnLoc = Location + Fwd * 180;
		SpawnLoc.Z = Location.Z + 160;
		Path = "player_offset";
	}

	SpawnRot.Yaw = Rotation.Yaw;
	Body = Spawn(class'HB2Body',,, SpawnLoc, SpawnRot);
	if (Body == None)
		Warn("HB2: body spawn FAILED");
	else
		Log("HB2: spawned body="$Body$" path="$Path$" at="$Body.Location);
}

function bool ManualMountMode()
{
 return HB2TestGame(Level.Game)!=None && HB2TestGame(Level.Game).bManualMount;
}
exec function HB2Use()
{
 if(Role!=ROLE_Authority || !ManualMountMode() || Level.NetMode!=NM_Standalone)return;
 if(bEntered) { TryLeaveBody(); return; }
 TryMountBody();
}
function TryMountBody()
{
 local HB2Body B,Best;
 local float D,BestDist; local vector Q,H;
 if(bEntered || Health<=0)return;
 BestDist=241;
 foreach AllActors(class'HB2Body',B)
 {
  D=VSize(B.Location-Location);
  if(B.UsesSplitBulldog())
  {
   Q=(Location-B.Location) << B.Rotation;
   H=B.ChassisHalfUU;
   Q.X=FMax(0,Abs(Q.X)-H.X);
   Q.Y=FMax(0,Abs(Q.Y)-H.Y);
   Q.Z=FMax(0,Abs(Q.Z)-H.Z);
   D=VSize(Q);
   if(D>100)continue;
  }
  if(D<BestDist && B.bReady && !B.bArmorDestroyed && B.CrushDriver==None && B.ExternalSeat==None && FastTrace(B.Location,Location))
  { Best=B; BestDist=D; }
 }
 if(Best==None){ClientMessage("No free vehicle nearby");return;}
 Body=Best;
 EnterBody();
}
function bool TryLeaveBody()
{
 local vector X,Y,Z,P,H,N,Extent,Base;
 local int I;
 local float SideUU,FloorReach; local HB2Body B;
 if(!bEntered || Body==None)return False;
 B=Body;
 SideUU=B.ChassisHalfUU.Y;FloorReach=300; if(B.UsesSplitBulldog()){SideUU=FMax(SideUU,205);FloorReach=FMax(300,B.ChassisHalfUU.Z+220);}
 if(VSize(B.Velocity)>80){ClientMessage("Stop the vehicle before exiting");return False;}
 GetAxes(B.Rotation,X,Y,Z);
 X.Z=0;Y.Z=0;X=Normal(X);Y=Normal(Y);
 Extent.X=CollisionRadius;Extent.Y=CollisionRadius;Extent.Z=CollisionHeight;
 for(I=0;I<4;I++)
 {
  Base=B.Location;
  if(I==0)Base+=Y*(SideUU+CollisionRadius+45);
  if(I==1)Base-=Y*(SideUU+CollisionRadius+45);
  if(I==2)Base-=X*(B.ChassisHalfUU.X+CollisionRadius+45);
  if(I==3)Base+=X*(B.ChassisHalfUU.X+CollisionRadius+45);
  Base.Z+=100;
  if(Trace(H,N,Base-vect(0,0,1)*FloorReach,Base,False)==None || N.Z<0.7){Log("HB2_MOUNT exit floor fail i="$I$" base="$Base$" n="$N);continue;}
  P=H+vect(0,0,1)*(CollisionHeight+CollisionRadius+16);
  if(Trace(H,N,P,Base,True,Extent)!=None){Log("HB2_MOUNT exit sweep fail i="$I$" P="$P$" H="$H$" extent="$Extent);continue;} if(!FastTrace(P,B.Location+vect(0,0,45))){Log("HB2_MOUNT exit sight fail i="$I$" P="$P$" car="$B.Location);continue;}
  SetCollision(bMountCollide,bMountBlock,bMountBlockPlayers);bCollideWorld=bMountWorld;
  if(!SetLocation(P)){Log("HB2_MOUNT exit placement fail i="$I$" P="$P);SetCollision(False,False,False);bCollideWorld=False;continue;}
  BeforeLeaveBody();
  B.LastGas=0;B.LastSteer=0;B.LastBrake=1;B.bDriverActive=False;
  B.SetCrushDriver(None);
  if(DriveIX!=None){RemoveInteraction(DriveIX);DriveIX=None;}
  bEntered=False;Body=None;bHidden=bMountHidden;bBehindView=bMountBehind;
  Velocity=vect(0,0,0);Acceleration=vect(0,0,0);
  GotoState('PlayerWalking');SetPhysics(PHYS_Falling);
  Log("HB2_MOUNT exit body="$B$" location="$Location);
  return True;
 }
 ClientMessage("No safe exit position");
 return False;
}
function BeforeLeaveBody() {}
function EnterBody()
{
	if (Body == None)
		return;
	if(ManualMountMode())
 {
  if(Body.CrushDriver!=None || Body.ExternalSeat!=None)return;
  bMountHidden=bHidden;bMountBehind=bBehindView;bMountCollide=bCollideActors;bMountBlock=bBlockActors;bMountBlockPlayers=bBlockPlayers;bMountWorld=bCollideWorld;
 }
 bEntered = True;
	bHidden = True;
	bBehindView = True;
	SetCollision(False, False, False);
	bCollideWorld = False;
	SetPhysics(PHYS_None);
	if(!ManualMountMode()){Health=9999;ReducedDamageType='God';}
	Body.SetCrushDriver(Self);
 SetLocation(Body.DriverSeatLocation());
 if(Level.NetMode!=NM_Standalone) GotoState('HBNetDriving');
	if(Level.NetMode!=NM_DedicatedServer && Player!=None) DriveIX = HB2Input(AddInteraction(class'HB2Input', True));
	if (DriveIX != None)
		DriveIX.AttachToBody(Body, Self);
	else
		Warn("HB2: AddInteraction(HB2Input) FAILED — WASD will not work");
	FitCameraToChassis();
	ResetBodyCamera("enter");
	Log("HB2: player entered "$Body$" input="$DriveIX$" bEntered="$bEntered
		$" crushInstigator="$Body.Instigator);
}

function float WrapCameraYaw(float YawUU)
{
	while (YawUU < 0.0)
		YawUU += 65536.0;
	while (YawUU >= 65536.0)
		YawUU -= 65536.0;
	return YawUU;
}

function float ShortestCameraYawDelta(float TargetYawUU, float FromYawUU)
{
	local float Delta;
	Delta = WrapCameraYaw(TargetYawUU) - WrapCameraYaw(FromYawUU);
	if (Delta > 32768.0)
		Delta -= 65536.0;
	else if (Delta < -32768.0)
		Delta += 65536.0;
	return Delta;
}

function FitCameraToChassis()
{
	if (Body == None)
		return;
	CameraDistanceUU = FMax(280.0, Body.ChassisHalfUU.X * 2.6 + 90.0);
	CameraHeightUU = FMax(80.0, Body.ChassisHalfUU.Z * 2.8 + 50.0);
	CameraTargetHeightUU = FMax(60.0, Body.ChassisHalfUU.Z * 1.8);
	CameraMinArmUU = FMax(45.0, Body.ChassisHalfUU.Z + 24.0);
	Log("HB2_CAMERA fit dist="$CameraDistanceUU$" height="$CameraHeightUU
		$" targetZ="$CameraTargetHeightUU$" half="$Body.ChassisHalfUU);
}

function ResetBodyCamera(optional string Reason)
{
	bCameraInitialized = False;
 bV154CameraHasSafe=False;
	CameraLastUpdateTime = Level.TimeSeconds;
	CameraCollisionHoldUntil = 0.0;
	NextCameraLogTime = 0.0;
	if (Body != None)
		CameraLastBodyLocation = Body.Location;
	Log("HB2_CAMERA reset reason="$Reason);
}

function vector V115CameraAnchor(vector Raw)
{
 local float RoofZ,Dist;
 local vector Safe,H,N;
 local Actor Hit;
 if(Body==None)return Raw;
 RoofZ=Body.Location.Z+class'HB2WorldQuery'.static.OBBSupportRadius(Body.ChassisHalfUU,Body.Rotation,vect(0,0,1))+14;
 Safe=Raw;
 if(Safe.Z>=RoofZ)return Safe;
 Safe.Z=RoofZ;
 // Do not move the camera pivot through a ceiling.
 if(class'HB2WorldQuery'.static.GroundQuery(Self,Raw,vect(0,0,1),RoofZ-Raw.Z,True,H,N,Dist,Hit))
    Safe.Z=FMax(Raw.Z,H.Z-10);
 return Safe;
}
function float V115CameraArm(vector Anchor,vector Offset)
{
 local vector H,N;
 local float Full,T,Arm;
 local Actor Hit;
 Full=VSize(Offset);Arm=Full;
 if(Full<0.01)return 0;
 // An extent sweep protects the near plane; a line trace guards thin BSP.
 if(class'HB2WorldQuery'.static.SweepExtent(Self,Anchor,Anchor+Offset,vect(8,8,8),True,H,N,T,Hit))
   Arm=FMin(Arm,FMax(0,VSize(H-Anchor)-4));
 if(Trace(H,N,Anchor+Offset,Anchor,False)!=None)
   Arm=FMin(Arm,FMax(0,VSize(H-Anchor)-CameraCollisionPaddingUU));
 return Arm;
}
function bool V124OutsideHull(vector P)
{
 local vector L,H;
 if(Body==None)return True;
 L=(P-Body.Location)<<Body.Rotation;
 H=Body.ChassisHalfUU+vect(12,12,12);
 return Abs(L.X)>H.X || Abs(L.Y)>H.Y || Abs(L.Z)>H.Z;
}
simulated function bool V154CameraClear(vector P)
{
 local vector N;
 return PointCheck(P,N,True,vect(8,8,8),class'HB2WorldQuery'.static.VehicleTraceFlags(True))==None;
}
simulated function vector V154CameraFinal(vector Anchor,vector Desired,vector Current)
{
 local vector H,N,P,D;
 local int I;
 if(Body==None || !Body.bV154Active)return Current;
 if(V154CameraClear(Current)){V154CameraLastSafe=Current;bV154CameraHasSafe=True;return Current;}
 // Search along arm and neighbouring free space. Endpoint checks are
 // mandatory; a clear trace from a solid start is not sufficient.
 for(I=1;I<=8;I++){
  P=Anchor+(Current-Anchor)*(1.0-float(I)/9);
  if(V154CameraClear(P)){V154CameraLastSafe=P;bV154CameraHasSafe=True;return P;}
 }
 for(I=0;I<6;I++){
  D=vect(0,0,0);
  if(I==0)D=vect(0,0,1);else if(I==1)D=vect(0,0,-1);
  else if(I==2)D=vect(1,0,0);else if(I==3)D=vect(-1,0,0);
  else if(I==4)D=vect(0,1,0);else D=vect(0,-1,0);
  P=Anchor+D*70;
  if(V154CameraClear(P) && Trace(H,N,P,Anchor,False)==None){V154CameraLastSafe=P;bV154CameraHasSafe=True;return P;}
 }
 if(bV154CameraHasSafe && VSize(V154CameraLastSafe-Anchor)<FMax(350,VSize(Desired)+150) && V154CameraClear(V154CameraLastSafe))return V154CameraLastSafe;
 return Current;
}
function vector V124ResolveCamera(vector Anchor,vector Desired,vector Current)
{
 local vector P,D,Best,Side,H,N;
 local float Arm,Score,BestScore,T;
 local int I;
 local Actor Hit;
 if(!bV124CameraOcclusion || Body==None)return Current;
 // Prefer the normal camera if it clears the rotated hull and is not too close.
 if(V124OutsideHull(Current) && VSize(Current-Anchor)>48 && (!Body.bV154Active || V154CameraClear(Current)))return Current;
 Side=Normal(vect(0,0,1) Cross Desired);
 Best=Current;BestScore=-1;
 for(I=0;I<5;I++)
 {
  if(I==0)D=Desired+vect(0,0,120);
  else if(I==1)D=Desired+Side*90+vect(0,0,80);
  else if(I==2)D=Desired-Side*90+vect(0,0,80);
  else if(I==3)D=vect(0,0,140);
  else D=Desired*0.5+vect(0,0,60);
  Arm=V115CameraArm(Anchor,D);P=Anchor+Normal(D)*Arm;
  if(!V124OutsideHull(P) || Arm<12)continue;
  if(class'HB2WorldQuery'.static.SweepExtent(Self,P,P+vect(0,0,1),vect(8,8,8),True,H,N,T,Hit))continue;
  Score=Arm-0.25*VSize(P-(Anchor+Desired));
  if(Score>BestScore){Best=P;BestScore=Score;}
 }
 if(BestScore<0 && V124OutsideHull(Anchor))return Anchor;
 return Best;
}
function CalcBodyCamera(out vector CameraLocation, out rotator CameraRotation)
{
	local vector X, Y, Z, RawTarget, DesiredOffset, ArmDir, HitLoc, HitNorm;
	local Actor Hit;
	local rotator Flat;
	local float Now, Dt, Alpha, YawDelta, YawStep, MaxYawStep;
	local float FullArmUU, BlockedArmUU, BodyYawUU;
	local bool bBlocked, bTeleported;

	if (Body == None)
		return;

	Now = Level.TimeSeconds;
	Dt = FClamp(Now - CameraLastUpdateTime, 0.0, 0.1);
	bTeleported = bCameraInitialized
		&& VSize(Body.Location - CameraLastBodyLocation) > CameraTeleportDistanceUU;
	if (bTeleported)
	{
		Log("HB2_CAMERA teleport_snap deltaUU="
			$VSize(Body.Location - CameraLastBodyLocation));
		bCameraInitialized = False;
 bV154CameraHasSafe=False;
	}

	RawTarget = Body.Location + vect(0,0,1) * CameraTargetHeightUU;
 if(bV115CameraCollision)RawTarget=V115CameraAnchor(RawTarget);
	BodyYawUU = WrapCameraYaw(Body.Rotation.Yaw);
	if (!bCameraInitialized)
	{
		CameraYawUU = BodyYawUU;
		CameraTargetUU = RawTarget;
		CameraArmUU = VSize(vect(-1,0,0) * CameraDistanceUU
			+ vect(0,0,1) * CameraHeightUU);
		bCameraInitialized = True;
		Log("HB2_CAMERA init yawUU="$CameraYawUU$" target="$CameraTargetUU);
	}
	else
	{
		YawDelta = ShortestCameraYawDelta(BodyYawUU, CameraYawUU);
		Alpha = FClamp(CameraYawFollowRate * Dt, 0.0, 1.0);
		YawStep = YawDelta * Alpha;
		MaxYawStep = CameraMaxYawRateUU * Dt;
		YawStep = FClamp(YawStep, -MaxYawStep, MaxYawStep);
		CameraYawUU = WrapCameraYaw(CameraYawUU + YawStep);

		Alpha = FClamp(CameraTargetFollowRate * Dt, 0.0, 1.0);
		CameraTargetUU += (RawTarget - CameraTargetUU) * Alpha;
	}

	Flat.Yaw = int(CameraYawUU);
	Flat.Pitch = 0;
	Flat.Roll = 0;
	GetAxes(Flat, X, Y, Z);
	DesiredOffset = -X * CameraDistanceUU + vect(0,0,1) * CameraHeightUU;
	FullArmUU = VSize(DesiredOffset);
	if (FullArmUU < 1.0)
		FullArmUU = 1.0;
	ArmDir = DesiredOffset / FullArmUU;

	if(bV115CameraCollision)
 {
  CameraTargetUU=V115CameraAnchor(CameraTargetUU);
  BlockedArmUU=V115CameraArm(CameraTargetUU,DesiredOffset);
  bBlocked=(BlockedArmUU<FullArmUU-0.1);
  if(bBlocked)
  {
   CameraArmUU=FMin(CameraArmUU,BlockedArmUU);
   CameraCollisionHoldUntil=Now+CameraCollisionHoldSeconds;
  }
  else if(Now>=CameraCollisionHoldUntil)
   CameraArmUU+=(FullArmUU-CameraArmUU)*FClamp(CameraCollisionReleaseRate*Dt,0,1);
  CameraArmUU=FClamp(CameraArmUU,0,FullArmUU);
  CameraLocation=CameraTargetUU+ArmDir*CameraArmUU;
  CameraLocation=V124ResolveCamera(CameraTargetUU,DesiredOffset,CameraLocation);CameraLocation=V154CameraFinal(CameraTargetUU,DesiredOffset,CameraLocation);
 }
 else
 {
Hit = Trace(HitLoc, HitNorm,
		CameraTargetUU + ArmDir * FullArmUU, CameraTargetUU, False);
	if (Hit != None)
	{
		bBlocked = True;
		BlockedArmUU = FClamp(VSize(HitLoc - CameraTargetUU)
			- CameraCollisionPaddingUU, CameraMinArmUU, FullArmUU);
		// Contract immediately to remain in front of geometry. Keeping the
		// camera on ArmDir avoids sideways jumps from changing surface normals.
		if (BlockedArmUU < CameraArmUU)
			CameraArmUU = BlockedArmUU;
		CameraCollisionHoldUntil = Now + CameraCollisionHoldSeconds;
	}
	else if (Now >= CameraCollisionHoldUntil)
	{
		// Release slowly after an obstruction so one-frame trace changes do not
		// throw the camera back to full distance.
		Alpha = FClamp(CameraCollisionReleaseRate * Dt, 0.0, 1.0);
		CameraArmUU += (FullArmUU - CameraArmUU) * Alpha;
	}
	CameraArmUU = FClamp(CameraArmUU, CameraMinArmUU, FullArmUU);
	CameraLocation = CameraTargetUU + ArmDir * CameraArmUU;

 }
 CameraRotation = rotator(CameraTargetUU - CameraLocation);
	CameraRotation.Roll = 0;

	if (Abs(Body.LastSteer) > 0.05 && Now >= NextCameraLogTime)
	{
		NextCameraLogTime = Now + 0.5;
		Log("HB2_CAMERA t="$Now$" bodyYawUU="$BodyYawUU
			$" cameraYawUU="$CameraYawUU
			$" shortestDeltaUU="$ShortestCameraYawDelta(BodyYawUU, CameraYawUU)
			$" armUU="$CameraArmUU$" blocked="$bBlocked);
	}

	CameraLastUpdateTime = Now;
	CameraLastBodyLocation = Body.Location;
}

function bool NeedBody()
{
	if (Body == None || Body.bDeleteMe)
	{
		ClientMessage("HB2: no body");
		return False;
	}
	return True;
}

exec function HB2Help()
{
	ClientMessage("HB2: HB2Dump HB2Reset HB2Physics HB2Collision HB2Impulse HB2SteerMode HB2Wheels HB2Test HB2Obstacles");
	ClientMessage("HB2: HB2AntiRoll HB2Torque4WD toggles (manual testing only)");
	ClientMessage("HB2: WASD drive (W/S gas, A/D front steer in p2_tires), Space/Duck brake, F3 HUD");
}

// P2.6b A/B test without recompilation: physical StaticMesh contacts from
// front-of-wheel probe rays. Visual wheel positions are unchanged.
exec function HB2AntiRoll()
{
    if (!NeedBody()) return;
    Body.bAntiRollEnabled = !Body.bAntiRollEnabled;
    ClientMessage("HB2 anti-roll="$Body.bAntiRollEnabled);
    Log("HB2_ANTIROLL_TOGGLE t="$Level.TimeSeconds$" enabled="$Body.bAntiRollEnabled);
}

exec function HB2Torque4WD()
{
    if (!NeedBody()) return;
    Body.bTorque4WDEnabled = !Body.bTorque4WDEnabled;
    ClientMessage("HB2 torque 4WD="$Body.bTorque4WDEnabled);
    Log("HB2_TORQUE4WD_TOGGLE t="$Level.TimeSeconds$" enabled="$Body.bTorque4WDEnabled);
}

exec function HB2Obstacles()
{
	if (!NeedBody()) return;
	Body.bWheelObstacleContactsEnabled = !Body.bWheelObstacleContactsEnabled;
	ClientMessage("HB2 wheel obstacle collisions="$Body.bWheelObstacleContactsEnabled
		$" contacts="$Body.WheelObstacleContactCount
		$" total="$Body.WheelObstacleContactTotal);
	Log("HB2_P26B TOGGLE enabled="$Body.bWheelObstacleContactsEnabled
		$" t="$Level.TimeSeconds);
}

exec function HB2Wheels()
{
	if (!NeedBody()) return;
	if (Body.bVisualWheelsEnabled)
	{
		Body.bVisualWheelsEnabled = False;
		Body.DestroyVisualWheels();
		ClientMessage("HB2 visual wheels OFF");
	}
	else
	{
		Body.bVisualWheelsEnabled = True;
		Body.SpawnVisualWheels();
		ClientMessage("HB2 visual wheels ON");
	}
	Log("HB2_VIS_WHEELS enabled="$Body.bVisualWheelsEnabled);
}

exec function HB2Mark()
{
 if(!NeedBody())return;
 if(Body.Role!=ROLE_Authority){ClientMessage("HB2Mark: authority/standalone only");return;}
 if(!Body.bV158Recorder){ClientMessage("HB2Mark: recorder disabled");return;}
 if(Body.V158Events>=12){ClientMessage("HB2Mark: session event budget reached");return;}
 Body.bV158Manual=True;ClientMessage("HB2Mark: capture requested");
 Log("HB2_FR_MARK body="$Body$" t="$Level.TimeSeconds$" step="$Body.TotalStepCount);
}
exec function HB2Dump()
{
	if (!NeedBody()) return;
	ClientMessage("HB2 loc="$Body.Location$" vel="$Body.Velocity$" contacts="$Body.ContactCount$" hit="$Body.LastHitKind$" pen="$Body.LastMaxPenUU$" gas="$Body.LastGas$" str="$Body.LastSteer);
	Log("HB2_DUMP loc="$Body.Location$" vel="$Body.Velocity$" contacts="$Body.ContactCount$" hit="$Body.LastHitKind$" mode="$Body.SteerMode);
}

exec function HB2Reset()
{
	if (!NeedBody()) return;
	if (Body.RecoverUpright())
	{
		ResetBodyCamera("HB2Reset");
		ClientMessage("HB2 reset upright yaw="$Body.Core.OutYaw_rad
			$" pitch="$Body.Core.OutPitch_rad$" roll="$Body.Core.OutRoll_rad);
	}
	else
	{
		ClientMessage("HB2 reset FAILED "$Body.LastRecoverReason, 'Event');
		Warn("HB2_RESET player-facing fail reason="$Body.LastRecoverReason);
	}
}

exec function HB2Physics()
{
	if (!NeedBody()) return;
	ClientMessage("HB2 mass="$Body.MassKg$" profile="$Body.ChassisProfile$" half="$Body.ChassisHalfUU$" rest="$Body.Restitution$" fric="$Body.Friction$" core="$Body.Core.bReady);
	if (Body.Vis != None)
		ClientMessage("HB2 vis mesh="$Body.Vis.MeshName$" size="$Body.Vis.MeshLocalSize$" scale="$Body.Vis.DrawScale$" pivot="$Body.Vis.PrePivot);
}

exec function HB2Collision()
{
	if (!NeedBody()) return;
	ClientMessage("HB2 hit="$Body.LastHitKind$" actor="$Body.LastHitActor$" penUU="$Body.LastMaxPenUU$" contacts="$Body.ContactCount);
}

exec function HB2Impulse(float Vx, float Vy, float Vz)
{
	local vector Imp;
	if (!NeedBody()) return;
	Imp.X = Vx; Imp.Y = Vy; Imp.Z = Vz;
	Body.ImpulseUU(Imp);
	ClientMessage("HB2 impulse "$Vx$","$Vy$","$Vz);
}

exec function HB2SteerMode(optional int Mode)
{
	if (!NeedBody()) return;
	if (Mode == 0)
		Body.SteerMode = "yaw";
	else if (Mode == 1)
		Body.SteerMode = "strafe_diag";
	else if (Body.SteerMode == "yaw")
		Body.SteerMode = "strafe_diag";
	else
		Body.SteerMode = "yaw";
	ClientMessage("HB2 SteerMode="$Body.SteerMode$" (0=yaw steer, 1=P0 strafe diag)");
	Log("HB2_STEERMODE "$Body.SteerMode);
}

exec function HB2Test()
{
	ClientMessage("HB2 auto: Launch-HB227VehicleV2-P0.cmd  manual: Launch-HB227VehicleV2-Manual.cmd");
}

event PlayerCalcView(out actor ViewActor, out vector CameraLocation, out rotator CameraRotation)
{
 if(Level.NetMode==NM_Client)NetAttachClient();
	if (Body == None || !bEntered)
	{
		Super.PlayerCalcView(ViewActor, CameraLocation, CameraRotation);
		return;
	}
	// Authoritative camera path. HB2Input does not participate in CalcView.
	ViewActor = Body;
	if(Body.UsesSplitBulldog() && bBulldogOrbit)CalcBulldogView(CameraLocation,CameraRotation); else CalcBodyCamera(CameraLocation, CameraRotation);
	ViewRotation = CameraRotation;
}

function VehicleDestroyed(Pawn Killer,name DamageType,vector HitLocation)
{
 bEntered=False;
 Body=None;
 SetTimer(0,False);
 if(DriveIX!=None){RemoveInteraction(DriveIX);DriveIX=None;}
 ReducedDamageType='';
 Health=0;
 Died(Killer,DamageType,HitLocation);
}
event TakeDamage(int Damage,Pawn EventInstigator,vector HitLocation,vector Momentum,name DamageType)
{
 if(bEntered){if(Body!=None && EventInstigator!=None && EventInstigator.IsA('Titan') && DamageType=='hacked')Body.TakeDamage(Damage,EventInstigator,HitLocation,Momentum,DamageType);return;}
 Super.TakeDamage(Damage,EventInstigator,HitLocation,Momentum,DamageType);
}
event Destroyed()
{
	if (Body != None && Body.CrushDriver == Self)
		Body.SetCrushDriver(None);
	Super.Destroyed();
}

state HBNetDriving
{
 event PlayerTick(float DT) { if(Level.NetMode==NM_Client)NetAttachClient(); }
}
defaultproperties
{
	bInvertThrottleAxis=False
	bInvertSteerAxis=False
	bV115CameraCollision=True
 bV124CameraOcclusion=True
 CameraDistanceUU=280.0
	CameraHeightUU=80.0
	CameraTargetHeightUU=60.0
	CameraYawFollowRate=3.5
	CameraMaxYawRateUU=14000.0
	CameraTargetFollowRate=10.0
	CameraCollisionReleaseRate=3.0
	CameraCollisionPaddingUU=12.0
	CameraCollisionHoldSeconds=0.15
	CameraMinArmUU=45.0
	CameraTeleportDistanceUU=600.0
}
