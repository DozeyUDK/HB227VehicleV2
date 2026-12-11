//=============================================================================
// HB2SpireDriveGate - scripted in-engine vehicle drive on SpireVillage.
// Opt-in only via HB2TestGame ?hb2spire=1. No OS/HID control or map mutation.
// The sweep logs actual Core3D tyre/chassis telemetry, not synthesized results.
//=============================================================================
class HB2SpireDriveGate expands Info;

var HB2Body TestBody;
var vector CarStart, CarForward;
var rotator CarRot;
var bool bFinished;
var int Phase, WaitTicks;
var string ResultSpawn, ResultDrive, ResultSteer, ResultBrake;
var string ResultReverse, ResultStable, ResultObstacle, ResultIdle, ResultFastSteer, ResultDiesel;
var string ResultNoThrottle, ResultDirectionChange;
var float NeutralInjectedRPM, NeutralFinalSpeedUU, NeutralDisplacementUU;
var float NeutralBaseSpeedUU, NeutralBaseDriftUU;
var float LeftYaw, RightYaw, BrakeStartSpeed, BrakeEndSpeed;
var float DriveDistanceUU, DrivePeakSpeedUU;
var float ReverseDistanceUU, ObstacleOnDistanceUU, ObstacleOffDistanceUU;
var int ObstacleOnHits, ObstacleOffHits;
var float PeakAzMps2, PeakPenUU;
var int WorstWheelCount, PeakChassisContacts, PeakObstacleContacts;
var int SampleSteps, SampleLost, SampleChassis, SampleGeom, IdleSamples, IdleSat, DriveSamples, DriveSlopes;
var float IdlePeakRoll, IdlePeakLat, DrivePeak, DriveMinNZ;
var vector IdleStartLoc;
var float IdleDriftUU, IdleEndSpeedMps, FastYawDelta, FastEffectiveSteer;
var int FastWheelLossSteps, FastGeomGlitches;
var float DieselLaunchDemand, DieselMidDemand, DieselTopDemand;

function PostBeginPlay()
{
    Super.PostBeginPlay();
    Phase = 0;
    WaitTicks = 0;
    ResultSpawn = "NOT_RUN";
    ResultDrive = "NOT_RUN";
    ResultSteer = "NOT_RUN";
    ResultBrake = "NOT_RUN";
    ResultReverse = "NOT_RUN";
    ResultStable = "NOT_RUN";
    ResultObstacle = "NOT_RUN";
    ResultIdle = "NOT_RUN";
    ResultFastSteer = "NOT_RUN";
    ResultDiesel = "NOT_RUN";
    ResultNoThrottle = "NOT_RUN";
    ResultDirectionChange = "NOT_RUN";
    WorstWheelCount = 4;
    Log("HB2_SPIRE START map="$Level$" physics=Core3D scripted_controls=WASD_sequence");
    SetTimer(0.30, True);
}

function bool FindVehicle()
{
    local HB2Body B;
    if (TestBody != None && !TestBody.bDeleteMe)
        return TestBody.bReady && TestBody.Core != None && TestBody.Core.bReady;
    foreach AllActors(class'HB2Body', B)
    {
        if (B != None && !B.bDeleteMe)
        {
            TestBody = B;
            return TestBody.bReady && TestBody.Core != None && TestBody.Core.bReady;
        }
    }
    return False;
}

// Conservative playable BSP site around the map's own PlayerStarts.
// No fixed SpireVillage coordinates or map edits. Report a missing site, never
// pretend a vehicle was able to drive.
function bool ProbeSite(vector Candidate, rotator Heading, out vector ComOut)
{
    local vector P,N,Floor,Probe,Attach;
    local Actor H, Ground;
    local float D,MinZ,MaxZ;
    local int i;
    if (!class'HB2WorldQuery'.static.GroundQuery(TestBody,Candidate+vect(0,0,320),vect(0,0,-1),960,True,Floor,N,D,Ground))
        return False;
    if (Ground != Level || N.Z < 0.995)
        return False;
    ComOut = Floor + vect(0,0,1)*(TestBody.ChassisSpawnHeightUU()+16.0);
    MinZ = 999999;
    MaxZ = -999999;
    for (i=0;i<4;i++)
    {
        Attach=ComOut+(TestBody.SuspensionAttachmentUU[i] >> Heading);
        if (!class'HB2WorldQuery'.static.GroundQuery(TestBody,Attach+vect(0,0,80),vect(0,0,-1),300,True,P,N,D,H))
            return False;
        if (H != Level || N.Z < 0.995) return False;
        MinZ=FMin(MinZ,P.Z); MaxZ=FMax(MaxZ,P.Z);
    }
    if (MaxZ-MinZ > 1.0) return False;
    for (i=1;i<=4;i++)
    {
        Probe=Floor+vector(Heading)*float(i*220)+vect(0,0,120);
        if (!class'HB2WorldQuery'.static.GroundQuery(TestBody,Probe,vect(0,0,-1),250,True,P,N,D,H))
            return False;
        if (H != Level || N.Z < 0.995 || Abs(P.Z-Floor.Z)>2.0) return False;
    }
    return True;
}

function bool FindStartingSite()
{
    local PlayerStart PS;
    local vector P,N,Floor,Position,Probe;
    local Actor H;
    local float D;
    local rotator R;
    local int X,Y,K;
    if (InStr(string(Level),"HB227-TerrainRally")>=0)
    {
        P=vect(216,-64,400);
        if(!class'HB2WorldQuery'.static.GroundQuery(TestBody,P,vect(0,0,-1),800,True,Floor,N,D,H) || !H.IsA('TerrainInfo'))
            return False;
        CarStart=Floor+vect(0,0,1)*(TestBody.ChassisSpawnHeightUU()+16.0);
        CarRot=rot(0,0,0);
        CarForward=vector(CarRot);
        Log("HB2_RALLY SITE fixed="$CarStart$" actor="$H$" normal="$N);
        return True;
    }
    foreach AllActors(class'PlayerStart',PS)
    {
        for(K=0;K<4;K++)
        {
            R=rot(0,0,0); R.Yaw=K*16384;
            for(X=-4;X<=4;X++)
                for(Y=-4;Y<=4;Y++)
                {
                    Probe=PS.Location+vect(1,0,0)*float(X*200)+vect(0,1,0)*float(Y*200);
                    if(!ProbeSite(Probe,R,Position)) continue;
                    CarStart=Position; CarRot=R; CarForward=vector(R);
                    Log("HB2_RALLY SITE BSP="$CarStart$" facing="$CarForward$" ps="$PS);
                    return True;
                }
        }
    }
    return False;
}

function bool ResetRun(vector InitialVelUU)
{
    TestBody.ClearSimControlState();
    TestBody.SetRotation(CarRot);
    TestBody.ResetTo(CarStart, InitialVelUU);
    TestBody.LastGas = 0;
    TestBody.LastSteer = 0;
    TestBody.LastBrake = 0;
    return VSize(TestBody.Location - CarStart) < 5.0;
}

function float VehicleSpeedUU()
{
    return VSize(TestBody.Velocity);
}

function SampleState()
{
    SampleSteps++;
    if (Phase==1)
    {
        DriveSamples++;
        if(DriveSamples%15==0 || DriveSamples>=230)
            Log("HB2_RALLY DRIVE_SAMPLE k="$DriveSamples$" loc="$TestBody.Location$" vel="$TestBody.Velocity
                $" gear="$TestBody.ForwardGear$" rpm="$TestBody.EngineRPM$" omega="$TestBody.WheelOmegaRadps[0]$" torque="$TestBody.WheelDriveTorqueNm[0]
                $" Fx="$(TestBody.LastTireFx[0]+TestBody.LastTireFx[1]+TestBody.LastTireFx[2]+TestBody.LastTireFx[3])
                $" Fy="$(TestBody.LastTireFy[0]+TestBody.LastTireFy[1]+TestBody.LastTireFy[2]+TestBody.LastTireFy[3])
                $" mu="$TestBody.LastTireMaxMuUtil$" n="$TestBody.LastWheelNormal[0]$" wheels="$TestBody.WheelContactCount$" contacts="$TestBody.ContactCount);
        DrivePeak=FMax(DrivePeak,VehicleSpeedUU());
        if (TestBody.LastWheelNormal[0].Z>0 && TestBody.LastWheelNormal[0].Z<0.98) DriveSlopes++;
        if (DriveMinNZ==0) DriveMinNZ=1.0;
        if(TestBody.LastWheelNormal[0].Z>0) DriveMinNZ=FMin(DriveMinNZ,TestBody.LastWheelNormal[0].Z);
    }
    if (Phase>=9 && Phase<=17)
    {
        IdleSamples++;
        if (TestBody.LastTireMaxMuUtil>=0.99) IdleSat++;
        IdlePeakRoll=FMax(IdlePeakRoll,Abs(TestBody.Core.OutAngX_radps));
        IdlePeakLat=FMax(IdlePeakLat,Abs(TestBody.LastBodyLateralSpeedMps));
    }
    if (TestBody.WheelContactCount < 4) SampleLost++;
    if (TestBody.ContactCount > 0) SampleChassis++;
    if (TestBody.WheelContactCount < WorstWheelCount)
        WorstWheelCount = TestBody.WheelContactCount;
    if (TestBody.ContactCount > PeakChassisContacts)
        PeakChassisContacts = TestBody.ContactCount;
    if (TestBody.WheelObstacleContactCount > PeakObstacleContacts)
        PeakObstacleContacts = TestBody.WheelObstacleContactCount;
    if (Abs(TestBody.LastVertAccelMps2) > PeakAzMps2)
        PeakAzMps2 = Abs(TestBody.LastVertAccelMps2);
    if (TestBody.LastMaxPenUU > PeakPenUU)
        PeakPenUU = TestBody.LastMaxPenUU;
}

function DriveFor(float Seconds, float Gas, float Steer, float Brake)
{
    local int Steps, i;
    Steps = int(Seconds * 60 + 0.5);
    for (i = 0; i < Steps; ++i)
    {
        TestBody.LastGas = Gas;
        TestBody.LastSteer = Steer;
        TestBody.LastBrake = Brake;
        TestBody.bDriverActive = (Abs(Gas) > 0.05 || Abs(Steer) > 0.05 || Brake > 0.05);
        TestBody.PumpPhysics(1.0 / 60.0, 1.0 / 60.0);
        SampleState();
    }
}

function float SignedYawDelta(float StartYaw, float EndYaw)
{
    local float Delta;
    Delta = EndYaw - StartYaw;
    while (Delta > 3.14159265)
        Delta -= 6.2831853;
    while (Delta < -3.14159265)
        Delta += 6.2831853;
    return Delta;
}

function RunRetarderGate()
{
 local int Mode,CaseI,I,K,Grounded,AirImpulse;
 local float OldLimit,Gas,Speed0,Speed1,J,PeakMu,OffSpeed,OnSpeed;
 local bool OldEnabled;
 local vector V;
 OldLimit=TestBody.MaxRoadSpeedMps;
 OldEnabled=TestBody.bRetarderEnabled;
 TestBody.MaxRoadSpeedMps=7.0;
 for(CaseI=0;CaseI<2;CaseI++)
 {
  Gas=float(CaseI);
  for(Mode=0;Mode<2;Mode++)
  {
   ResetRun(CarForward*525.0);
   TestBody.bRetarderEnabled=False;
   for(I=0;I<4;I++) TestBody.WheelOmegaRadps[I]=10.0/class'HB2WorldQuery'.static.UUToM(TestBody.WheelRadiusUU[I]);
   TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
   V.X=TestBody.Core.OutVelX_mps; V.Y=TestBody.Core.OutVelY_mps; V.Z=TestBody.Core.OutVelZ_mps;
   Speed0=V Dot CarForward;
   TestBody.bRetarderEnabled=(Mode==1);
   J=0;PeakMu=0;Grounded=0;AirImpulse=0;
   for(K=0;K<60;K++)
   {
    TestBody.LastGas=Gas;
    TestBody.LastSteer=0;
    TestBody.LastBrake=0;
    TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
    J+=TestBody.LastRetarderImpulseNs;
    PeakMu=FMax(PeakMu,TestBody.LastTireMaxMuUtil);
    if(TestBody.LastCoastGroundWheels>0) Grounded++;
    else if(TestBody.LastRetarderImpulseNs>0.001) AirImpulse++;
   }
   V.X=TestBody.Core.OutVelX_mps; V.Y=TestBody.Core.OutVelY_mps; V.Z=TestBody.Core.OutVelZ_mps;
   Speed1=V Dot CarForward;
   if(Mode==0) OffSpeed=Speed1;
   else OnSpeed=Speed1;
   Log("HB2_V10_RETARDER gas="$Gas$" enabled="$TestBody.bRetarderEnabled$" start="$Speed0$" end="$Speed1$" impulse="$J$" mu="$PeakMu$" grounded="$Grounded$" airImpulse="$AirImpulse$" stepFail="$TestBody.StepFailureCount);
  }
  Log("HB2_V10_COMPARE gas="$Gas$" off="$OffSpeed$" on="$OnSpeed$" delta="$(OffSpeed-OnSpeed));
 }
 TestBody.MaxRoadSpeedMps=OldLimit;
 TestBody.bRetarderEnabled=OldEnabled;
 ResetRun(vect(0,0,0));
}
function FinishRun()
{
    if (bFinished)
        return;
    bFinished = True;
    SetTimer(0, False);
    TestBody.LastGas = 0;
    TestBody.LastSteer = 0;
    TestBody.LastBrake = 0;
    TestBody.bDriverActive = False;
    if (TestBody.StepFailureCount == 0 && TestBody.ActorSyncFailureCount == 0
        && TestBody.NonFiniteStateCount == 0)
        ResultStable = "PASS";
    else
        ResultStable = "FAIL";

    Log("HB2_RALLY DYNAMICS idleSamples="$IdleSamples$" idleSat="$IdleSat$" idlePeakRoll="$IdlePeakRoll$" idlePeakLat="$IdlePeakLat$" driveSamples="$DriveSamples$" driveSlopeSamples="$DriveSlopes$" drivePeakUU="$DrivePeak$" minNZ="$DriveMinNZ);
    Log("HB2_RALLY SAMPLE steps="$SampleSteps$" lost="$SampleLost$" chassis="$SampleChassis$" geom="$TestBody.WheelGeomGlitchCount);
    Log("HB2_SPIRE METRICS driveUU="$DriveDistanceUU
        $" maxSpeedUU="$DrivePeakSpeedUU$" leftYaw="$LeftYaw$" rightYaw="$RightYaw
        $" brakePreUU="$BrakeStartSpeed$" brakePostUU="$BrakeEndSpeed
        $" reverseUU="$ReverseDistanceUU$" obstacleOnUU="$ObstacleOnDistanceUU
        $" obstacleOffUU="$ObstacleOffDistanceUU$" onHits="$ObstacleOnHits
        $" offHits="$ObstacleOffHits$" minWheels="$WorstWheelCount
        $" maxChassisN="$PeakChassisContacts$" maxObstacleN="$PeakObstacleContacts
        $" peakAbsAz="$PeakAzMps2$" peakPenUU="$PeakPenUU
        $" idleDriftUU="$IdleDriftUU$" idleSpeedMps="$IdleEndSpeedMps
        $" fastYaw="$FastYawDelta$" fastSteerRad="$FastEffectiveSteer
        $" fastLostStep="$FastWheelLossSteps$" fastGeomReject="$FastGeomGlitches
        $" dieselA0="$DieselLaunchDemand$" dieselA12="$DieselMidDemand
        $" dieselA25="$DieselTopDemand$" idleInjected="$NeutralInjectedRPM
        $" neutralSpeedUU="$NeutralFinalSpeedUU$" neutralMoveUU="$NeutralDisplacementUU
        $" neutralBaseSpeedUU="$NeutralBaseSpeedUU$" neutralBaseDriftUU="$NeutralBaseDriftUU);
    Log("HB2_SPIRE GATE_DONE spawn="$ResultSpawn$" drive="$ResultDrive
        $" steer="$ResultSteer$" brake="$ResultBrake$" reverse="$ResultReverse
        $" stable="$ResultStable$" obstacle="$ResultObstacle
        $" idle="$ResultIdle$" fastSteer="$ResultFastSteer$" diesel="$ResultDiesel
        $" noThrottle="$ResultNoThrottle$" directionChange="$ResultDirectionChange
        $" stepFail="$TestBody.StepFailureCount
        $" syncFail="$TestBody.ActorSyncFailureCount
        $" nonFinite="$TestBody.NonFiniteStateCount);
    if(InStr(string(Level),"HB227-TerrainRally")>=0) { RunTerrainDropGate(); RunRetarderGate(); }
    if(InStr(string(Level),"HB227_V2_PhysicsSandbox")>=0) { RunSplitSlip(); RunLoggedEdge("BSP",vect(12199.17,11459.44,615.66),rot(4171,61041,2210)); RunLoggedEdge("Mesh",vect(11774.90,11531.58,675.90),rot(63644,8749,62696)); RunLoggedEdge("ExactV5Slope",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); RunLoggedEdge("ExactLong",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); RunLoggedEdge("ExactSteerLeft",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); RunLoggedEdge("ExactSteerRight",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); RunLoggedEdge("ExactReverse",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); RunLoggedEdge("ExactRecovery",vect(5648.22,17461.67,-749.19),rot(2719,49202,6088)); }
}

function RunLoggedEdge(string Label,vector At,rotator R)
{
    local int I,Hits,Fallbacks,Grounded,Limit;
    local float Peak,Dist;
    CarStart=At; CarRot=R; CarForward=vector(R);
    if(!ResetRun(vect(0,0,0))) { Log("HB2_V6_EDGE "$Label$" result=NOT_RUN reset"); return; }
    Limit=180; if(Label=="ExactReverse" || Label=="ExactRecovery" || Label=="ExactLong" || Label=="ExactSteerLeft" || Label=="ExactSteerRight") Limit=600; for(I=0;I<Limit;I++)
    {
        TestBody.LastGas=1; TestBody.bDriverActive=True; if(Label=="ExactSteerLeft") TestBody.LastSteer=-0.65; else if(Label=="ExactSteerRight") TestBody.LastSteer=0.65;
        if(Label=="ExactReverse") TestBody.LastGas=-1; if(Label=="ExactRecovery") { if(I<180){TestBody.LastGas=-1; TestBody.LastSteer=0;} else if(I<360){TestBody.LastGas=1; TestBody.LastSteer=0.65;} else {TestBody.LastGas=1; TestBody.LastSteer=0;} } TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
        if(TestBody.WheelContactCount>=2) Grounded++;
        if(TestBody.ContactCount>0)
        {
            Hits++;
            if(TestBody.LastChassisContactMode=="com_fallback") Fallbacks++;
        }
        Peak=FMax(Peak,TestBody.LastDriveMaxWheelSlipMps);
    }
    Dist=(TestBody.Location-At) Dot CarForward;
    Log("HB2_V6_EDGE "$Label$" displacement="$VSize(TestBody.Location-At)$" pos="$TestBody.Location$" rot="$TestBody.Rotation$" dist="$Dist$" speed="$VehicleSpeedUU()$" contacts="$Hits$" fallback="$Fallbacks$" grounded="$Grounded$" slip="$Peak);
}
function RunSplitSlip()
{
    local int I, GearAfter;
    local float RPM, Slip, Rear, Front;
    if(!FindStartingSite() || !ResetRun(vect(0,0,0))) {Log("HB2_V6_SPLIT result=NOT_RUN");return;}
    DriveFor(2.0,0,0,0);
    TestBody.ForwardGear=4;
    TestBody.LastEngagedDirection=1;
    TestBody.GearShiftCooldownSec=0.4;
    TestBody.WheelOmegaRadps[0]=80;
    TestBody.WheelOmegaRadps[1]=60;
    TestBody.EngineRPM=2100;
    for(I=0;I<120;I++)
    {
        TestBody.LastGas=1; TestBody.bDriverActive=True;
        TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
        if(I==0) GearAfter=TestBody.ForwardGear;
        RPM=FMax(RPM,TestBody.EngineRPM);
        if(I>=30) Slip=FMax(Slip,TestBody.LastDriveMaxWheelSlipMps);
        if(I<15)
        {
            Front+=Abs(TestBody.WheelDriveTorqueNm[0])+Abs(TestBody.WheelDriveTorqueNm[1]);
            Rear+=Abs(TestBody.WheelDriveTorqueNm[2])+Abs(TestBody.WheelDriveTorqueNm[3]);
        }
    }
    Log("HB2_V6_SPLIT gearFirst="$GearAfter$" maxRPM="$RPM$" slipAfterHalfSec="$Slip$" frontTorqueSum="$Front$" rearTorqueSum="$Rear$" speed="$VehicleSpeedUU()$" dist="$((TestBody.Location-CarStart) Dot CarForward));
}
function RunTerrainDropGate()
{
    local vector P,N;
    local Actor T;
    local float D,MinZ,PeakPen;
    local int I,Hits;
    if(!class'HB2WorldQuery'.static.GroundQuery(TestBody,vect(216,-64,400),vect(0,0,-1),800,True,P,N,D,T)
        || T==None || !T.IsA('TerrainInfo'))
    { Log("HB2_TERRAIN_DROP result=NOT_RUN fixture missing"); return; }
    TestBody.ClearSimControlState();
    TestBody.SetRotation(rot(0,0,32768));
    TestBody.ResetTo(P+vect(0,0,160),vect(0,0,0));
    MinZ=999999;
    for(I=0;I<150;I++)
    {
        TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
        MinZ=FMin(MinZ,TestBody.Location.Z-P.Z);
        if(TestBody.ContactCount>0 && TestBody.LastHitActor==T)
        {
            Hits++;
            PeakPen=FMax(PeakPen,TestBody.LastMaxPenUU);
        }
    }
    if(Hits>0 && MinZ>10.0 && TestBody.StepFailureCount==0 && TestBody.ActorSyncFailureCount==0)
        Log("HB2_TERRAIN_DROP result=PASS contacts="$Hits$" clearance="$MinZ$" peakPen="$PeakPen);
    else
        Log("HB2_TERRAIN_DROP result=FAIL contacts="$Hits$" clearance="$MinZ$" peakPen="$PeakPen);
}

function RunMeshContactGate()
{
    local vector P,N,Dir,Origin;
    local Actor Target;
    local float D,StartSpeed,MinSpeed,PeakPen;
    local int I,Hits;
    Origin=vect(-721.044128,-2317.963379,187.597778);
    Dir=Normal(vect(-0.231280,-0.972887,0));
    if(!class'HB2WorldQuery'.static.GroundQuery(TestBody,Origin,Dir,400,True,P,N,D,Target)
        || Target==None || !Target.IsA('StaticMeshActor'))
    {
        Log("HB2_MESH_GATE result=NOT_RUN missing verified staticmesh");
        return;
    }
    Log("HB2_MESH_GATE fixture="$Target$" point="$P$" normal="$N$" distance="$D);
    CarStart=Origin; CarRot=rotator(Dir); CarForward=Dir;
    if(!ResetRun(Dir*500.0))
    {
        Log("HB2_MESH_GATE result=NOT_RUN reset failed");
        return;
    }
    StartSpeed=500.0; MinSpeed=StartSpeed;
    for(I=0;I<90;I++)
    {
        TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
        if(TestBody.ContactCount>0 && TestBody.LastHitActor==Target)
        {
            Hits++;
            MinSpeed=FMin(MinSpeed,TestBody.Velocity Dot Dir);
            PeakPen=FMax(PeakPen,TestBody.LastMaxPenUU);
        }
    }
    if(Hits>0 && MinSpeed<StartSpeed*0.5 && TestBody.StepFailureCount==0 && TestBody.ActorSyncFailureCount==0)
        Log("HB2_MESH_GATE result=PASS contacts="$Hits$" minSpeed="$MinSpeed$" peakPen="$PeakPen);
    else
        Log("HB2_MESH_GATE result=FAIL contacts="$Hits$" minSpeed="$MinSpeed$" peakPen="$PeakPen);
}

function RunV101Replay()
{
 local int I,J,Mode,Lost,CenterCross;
 local vector P,V,H,N,Prev,Start;
 local rotator R;
 local Actor Hit;
 local float Dist,Speed,MinZ,StartTime;
 if(InStr(Caps(string(Level)),"SPIREVILLAGE")<0)
 { Log("HB2_V101_REPLAY NOT_RUN wrong map"); return; }
 for(Mode=0;Mode<2;Mode++)
 {
  TestBody.ClearSimControlState();
  R=rot(63904,28537,65211);
  P=vect(-15884.376953,8397.057617,-7634.243164);
  V=vect(-692.689941,251.333405,-105.849991);
  TestBody.SetRotation(R);
  TestBody.ResetTo(P,V);
  if(VSize(TestBody.Location-P)>5)
  { Log("HB2_V101_REPLAY NOT_RUN reset mismatch"); return; }
  TestBody.bRetarderEnabled=(Mode==1);
  Speed=(V dot vector(R))/52.5;
  for(J=0;J<4;J++)
   TestBody.WheelOmegaRadps[J]=Speed/class'HB2WorldQuery'.static.UUToM(TestBody.WheelRadiusUU[J]);
  MinZ=P.Z; Lost=0; CenterCross=0; StartTime=AppSeconds();
  for(I=0;I<240;I++)
  {
   Prev=TestBody.Location;
   TestBody.LastGas=1; TestBody.LastSteer=-1; TestBody.LastBrake=0;
   TestBody.PumpPhysics(1.0/60.0,1.0/60.0);
   P=TestBody.Location;
   if(TestBody.WheelContactCount==0) Lost++;
   MinZ=FMin(MinZ,P.Z);
   if(class'HB2WorldQuery'.static.SweepExtent(TestBody,Prev,P,vect(0,0,0),False,H,N,Dist,Hit) && Hit==Level && Dist<0.99)
   { CenterCross++; if(CenterCross<=4) Log("HB2_V101_CROSS step="$I$" from="$Prev$" to="$P$" hit="$H$" n="$N); }
   if(I%15==0)
   {
    Start=P+vect(0,0,256);
    if(class'HB2WorldQuery'.static.GroundQuery(TestBody,Start,vect(0,0,-1),768,False,H,N,Dist,Hit))
     Log("HB2_V101_PATH mode="$Mode$" step="$I$" loc="$P$" floor="$H$" normal="$N$" wheels="$TestBody.WheelContactCount$" hull="$TestBody.ContactCount);
    else Log("HB2_V101_PATH mode="$Mode$" step="$I$" loc="$P$" floor=NONE wheels="$TestBody.WheelContactCount);
   }
  }
  Log("HB2_V101_REPLAY mode="$Mode$" lost="$Lost$" centerCross="$CenterCross$" minZ="$MinZ$" end="$TestBody.Location$" ms="$(1000*(AppSeconds()-StartTime))$" failures="$TestBody.StepFailureCount$","$TestBody.ActorSyncFailureCount);
 }
 TestBody.LastGas=0; TestBody.LastSteer=0;
}

function Timer()
{
    local float Yaw0;
    local vector StartLoc;

    if (bFinished)
        return;
    if (!FindVehicle())
    {
        WaitTicks++;
        if (WaitTicks > 36)
        {
            Warn("HB2_SPIRE FAIL no ready HB2Body after spawn timeout");
            bFinished = True;
            SetTimer(0, False);
            Log("HB2_SPIRE GATE_DONE spawn=FAIL drive=NOT_RUN steer=NOT_RUN brake=NOT_RUN reverse=NOT_RUN stable=FAIL obstacle=NOT_RUN idle=NOT_RUN fastSteer=NOT_RUN diesel=NOT_RUN noThrottle=NOT_RUN directionChange=NOT_RUN stepFail=0 syncFail=0 nonFinite=0");
        }
        return;
    }

    if(Phase==0 && HB2TestGame(Level.Game).bV101Replay)
    { RunV101Replay(); bFinished=True; SetTimer(0,False); return; }
    if (Phase==0 && InStr(string(Level),"testmap-physics")>=0)
    {
        RunMeshContactGate();
        bFinished=True;
        SetTimer(0,False);
        return;
    }
    if (Phase == 0)
    {
        if (!FindStartingSite() || !ResetRun(vect(0,0,0)))
        {
            Warn("HB2_SPIRE FAIL no drivable site around PlayerStarts");
            ResultSpawn = "FAIL";
            FinishRun();
            return;
        }
        ResultSpawn = "PASS";
        Phase = 1;
        return;
    }

    if (Phase == 1)
    {
        ResetRun(vect(0,0,0));
        DrivePeakSpeedUU = 0;
        StartLoc = TestBody.Location;
        DriveFor(4.0, 0.70, 0.0, 0.0);
        DriveDistanceUU = (TestBody.Location - StartLoc) Dot CarForward;
        DrivePeakSpeedUU = VehicleSpeedUU();
        ResultDrive = "FAIL";
        if (DriveDistanceUU > 45.0 && DrivePeakSpeedUU > 40.0)
            ResultDrive = "PASS";
        Log("HB2_SPIRE DRIVE displacementUU="$DriveDistanceUU
            $" endSpeedUU="$DrivePeakSpeedUU$" result="$ResultDrive);
        Phase = 2;
        return;
    }

    if (Phase == 2)
    {
        ResetRun(vect(0,0,0));
        DriveFor(1.5, 0.60, 0.0, 0.0);
        Yaw0 = TestBody.Core.OutYaw_rad;
        DriveFor(2.5, 0.55, -0.65, 0.0);
        LeftYaw = SignedYawDelta(Yaw0, TestBody.Core.OutYaw_rad);
        Phase = 3;
        return;
    }

    if (Phase == 3)
    {
        ResetRun(vect(0,0,0));
        DriveFor(1.5, 0.60, 0.0, 0.0);
        Yaw0 = TestBody.Core.OutYaw_rad;
        DriveFor(2.5, 0.55, 0.65, 0.0);
        RightYaw = SignedYawDelta(Yaw0, TestBody.Core.OutYaw_rad);
        ResultSteer = "FAIL";
        if (LeftYaw * RightYaw < -0.001
            && Abs(LeftYaw) > 0.04 && Abs(RightYaw) > 0.04)
            ResultSteer = "PASS";
        Log("HB2_SPIRE STEER leftYaw="$LeftYaw$" rightYaw="$RightYaw
            $" result="$ResultSteer);
        Phase = 4;
        return;
    }

    if (Phase == 4)
    {
        ResetRun(vect(0,0,0));
        DriveFor(3.0, 0.80, 0.0, 0.0);
        BrakeStartSpeed = VehicleSpeedUU();
        DriveFor(2.0, 0.0, 0.0, 1.0);
        BrakeEndSpeed = VehicleSpeedUU();
        ResultBrake = "FAIL";
        if (BrakeStartSpeed > 40.0 && BrakeEndSpeed < BrakeStartSpeed * 0.85)
            ResultBrake = "PASS";
        Log("HB2_SPIRE BRAKE fromUU="$BrakeStartSpeed
            $" toUU="$BrakeEndSpeed$" result="$ResultBrake);
        Phase = 5;
        return;
    }

    if (Phase == 5)
    {
        ResetRun(vect(0,0,0));
        StartLoc = TestBody.Location;
        DriveFor(3.0, -0.65, 0.0, 0.0);
        ReverseDistanceUU = (TestBody.Location - StartLoc) Dot CarForward;
        ResultReverse = "FAIL";
        if (ReverseDistanceUU < -30.0)
            ResultReverse = "PASS";
        Log("HB2_SPIRE REVERSE signedUU="$ReverseDistanceUU
            $" result="$ResultReverse);
        Phase = 6;
        return;
    }

    if (Phase == 6)
    {
        ResetRun(CarForward * 300.0);
        TestBody.bWheelObstacleContactsEnabled = True;
        ObstacleOnHits = TestBody.WheelObstacleContactTotal;
        DriveFor(2.0, 0.60, 0.0, 0.0);
        ObstacleOnDistanceUU = (TestBody.Location - CarStart) Dot CarForward;
        ObstacleOnHits = TestBody.WheelObstacleContactTotal - ObstacleOnHits;
        Phase = 7;
        return;
    }

    if (Phase == 7)
    {
        ResetRun(CarForward * 300.0);
        TestBody.bWheelObstacleContactsEnabled = False;
        ObstacleOffHits = TestBody.WheelObstacleContactTotal;
        DriveFor(2.0, 0.60, 0.0, 0.0);
        ObstacleOffDistanceUU = (TestBody.Location - CarStart) Dot CarForward;
        ObstacleOffHits = TestBody.WheelObstacleContactTotal - ObstacleOffHits;
        TestBody.bWheelObstacleContactsEnabled = True;
        if (ObstacleOnHits > 0 && ObstacleOffHits == 0)
            ResultObstacle = "PASS";
        else if (ObstacleOnHits == 0 && ObstacleOffHits == 0)
            ResultObstacle = "NOT_RUN";
        else
            ResultObstacle = "FAIL";
        Log("HB2_SPIRE OBSTACLE onHits="$ObstacleOnHits
            $" offHits="$ObstacleOffHits$" onDistUU="$ObstacleOnDistanceUU
            $" offDistUU="$ObstacleOffDistanceUU$" result="$ResultObstacle);
        Phase = 8;
        return;
    }

    if (Phase == 8)
    {
        ResetRun(vect(0,0,0));
        // Exclude initial spring settling from the idle drift measurement.
        DriveFor(3.0, 0.0, 0.0, 0.0);
        IdleStartLoc = TestBody.Location;
        Phase = 9;
        return;
    }

    if (Phase >= 9 && Phase <= 17)
    {
        DriveFor(10.0, 0.0, 0.0, 0.0);
        StartLoc = TestBody.Location - IdleStartLoc;
        StartLoc.Z = 0;
        IdleDriftUU = VSize(StartLoc);
        IdleEndSpeedMps = class'HB2WorldQuery'.static.UUToM(VehicleSpeedUU());
        Log("HB2_SPIRE IDLE simSec="$((Phase - 8) * 10)
            $" horizontalDriftUU="$IdleDriftUU
            $" speedMps="$IdleEndSpeedMps
            $" wheels="$TestBody.WheelContactCount);
        if (Phase == 17)
        {
            ResultIdle = "FAIL";
            if (IdleDriftUU < 3.0 && IdleEndSpeedMps < 0.02)
                ResultIdle = "PASS";
            Phase = 18;
        }
        else
            Phase++;
        return;
    }

    if (Phase == 18)
    {
        // ~15.2 m/s initial highway-speed steering; logs contact loss and
        // actual yaw, unlike a low-speed steering-only confidence check.
        ResetRun(CarForward * 800.0);
        WaitTicks = TestBody.SuspensionContactLossStepCount;
        FastGeomGlitches = TestBody.WheelGeomGlitchCount;
        Yaw0 = TestBody.Core.OutYaw_rad;
        DriveFor(1.5, 0.25, 0.65, 0.0);
        FastYawDelta = SignedYawDelta(Yaw0, TestBody.Core.OutYaw_rad);
        FastWheelLossSteps = TestBody.SuspensionContactLossStepCount - WaitTicks;
        FastGeomGlitches = TestBody.WheelGeomGlitchCount - FastGeomGlitches;
        FastEffectiveSteer = TestBody.LastEffectiveSteerRad;
        ResultFastSteer = "FAIL";
        if (Abs(FastYawDelta) > 0.025 && TestBody.WheelContactCount >= 2)
            ResultFastSteer = "PASS";
        Log("HB2_SPIRE FAST_STEER initialSpeedUU=800 yawDelta="$FastYawDelta
            $" effectiveSteerRad="$FastEffectiveSteer
            $" wheelLossSteps="$FastWheelLossSteps
            $" geomReject="$FastGeomGlitches
            $" endWheels="$TestBody.WheelContactCount
            $" result="$ResultFastSteer);
        Phase = 19;
        return;
    }

    if (Phase == 19)
    {
        // Read the live rigid body's velocity-dependent tractive demand.
        // Only tests the drive curve; no invented gear/RPM/torque mechanics.
        ResetRun(vect(0,0,0));
        DieselLaunchDemand = TestBody.DesiredDriveAccelMps2();
        ResetRun(CarForward * 630.0); // 12 m/s
        DieselMidDemand = TestBody.DesiredDriveAccelMps2();
        ResetRun(CarForward * 1312.5); // 25 m/s
        DieselTopDemand = TestBody.DesiredDriveAccelMps2();
        ResultDiesel = "FAIL";
        if (DieselLaunchDemand > 5.50
            && DieselMidDemand > 3.0
            && DieselMidDemand < DieselLaunchDemand
            && DieselTopDemand < 0.05)
            ResultDiesel = "PASS";
        Log("HB2_SPIRE DIESEL a0="$DieselLaunchDemand
            $" a12="$DieselMidDemand$" a25="$DieselTopDemand
            $" result="$ResultDiesel);
        Phase = 20;
        return;
    }

    if (Phase == 20)
    {
        // Reproduce the user's ghost-drive condition: inject an angular
        // wheel overspeed with throttle=0 on grounded tyres.
        ResetRun(vect(0,0,0));
        DriveFor(0.2, 0.0, 0.0, 0.0);
        StartLoc = TestBody.Location;
        DriveFor(2.0, 0.0, 0.0, 0.0);
        NeutralBaseDriftUU = VSize(TestBody.Location - StartLoc);
        NeutralBaseSpeedUU = VehicleSpeedUU();
        ResetRun(vect(0,0,0));
        DriveFor(0.2, 0.0, 0.0, 0.0);
        TestBody.WheelOmegaRadps[0] = 50.0;
        TestBody.WheelOmegaRadps[1] = 50.0;
        TestBody.WheelOmegaRadps[2] = 50.0;
        TestBody.WheelOmegaRadps[3] = 50.0;
        NeutralInjectedRPM = 50.0;
        StartLoc = TestBody.Location;
        DriveFor(2.0, 0.0, 0.0, 0.0);
        NeutralDisplacementUU = VSize(TestBody.Location - StartLoc);
        NeutralFinalSpeedUU = VehicleSpeedUU();
        ResultNoThrottle = "FAIL";
        if (Abs(NeutralDisplacementUU - NeutralBaseDriftUU) < 3.0
            && Abs(NeutralFinalSpeedUU - NeutralBaseSpeedUU) < 6.0
            && Abs(TestBody.WheelOmegaRadps[0]) < 2.0
            && TestBody.EngineRPM <= TestBody.EngineIdleRPM + 25.0
            && TestBody.SoundPitch <= 65
            && TestBody.WheelDriveTorqueNm[0] == 0.0)
            ResultNoThrottle = "PASS";
        Log("HB2_SPIRE NO_THROTTLE injectedOmega=50 duration=2"
            $" movedUU="$NeutralDisplacementUU
            $" endSpeedUU="$NeutralFinalSpeedUU
            $" baselineUU="$NeutralBaseDriftUU
            $" baselineSpeedUU="$NeutralBaseSpeedUU
            $" omega="$TestBody.WheelOmegaRadps[0]
            $" engineRPM="$TestBody.EngineRPM
            $" pitch="$TestBody.SoundPitch
            $" driveTorque="$TestBody.WheelDriveTorqueNm[0]
            $" result="$ResultNoThrottle);
        Phase = 21;
        return;
    }

    if (Phase == 21)
    {
        ResetRun(vect(0,0,0));
        DriveFor(1.0, 0.80, 0.0, 0.0);
        DriveFor(0.8, -0.80, 0.0, 0.0);
        ResultDirectionChange = "FAIL";
        if (TestBody.DriveDirection == -1
            && TestBody.ForwardGear == 1
            && TestBody.WheelDriveTorqueNm[0] <= 0.0
            && TestBody.EngineRPM >= TestBody.EngineIdleRPM
            && TestBody.EngineRPM <= TestBody.EngineRedlineRPM)
            ResultDirectionChange = "PASS";
        Log("HB2_SPIRE REVERSE_MODE dir="$TestBody.DriveDirection
            $" gear="$TestBody.ForwardGear
            $" rpm="$TestBody.EngineRPM$" torqueNm="$TestBody.WheelDriveTorqueNm[0]
            $" pitch="$TestBody.SoundPitch$" result="$ResultDirectionChange);
        DriveFor(2.0, 0.0, 0.0, 0.0);
        if (TestBody.EngineRPM > TestBody.EngineIdleRPM + 25.0
            || TestBody.SoundPitch > 65
            || TestBody.WheelDriveTorqueNm[0] != 0.0)
            ResultDirectionChange = "FAIL";
        Log("HB2_SPIRE REVERSE_RELEASE rpm="$TestBody.EngineRPM
            $" pitch="$TestBody.SoundPitch
            $" torqueNm="$TestBody.WheelDriveTorqueNm[0]
            $" result="$ResultDirectionChange);
        FinishRun();
        return;
    }
}

defaultproperties
{
    bHidden=True
    bStatic=False
    bNoDelete=False
    RemoteRole=ROLE_None
}














