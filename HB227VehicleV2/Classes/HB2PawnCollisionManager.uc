class HB2PawnCollisionManager expands Info;
var HB2Body Body;
var HB2PawnBroadphase Broadphase;
var array<Pawn> Candidates;
var array<CreatureCarcass> CorpseCandidates;
var CreatureCarcass PendingCorpse[32];
var float PendingDamage[32];
var int CarcassHitCount;
var vector PreviousWheel[6];
var int ScanCount,WheelHitCount,UnderbodyHitCount,BlockCount;
var float NextReport;
function RefreshCandidates(float DT)
{
 local Pawn P;
 local float Reach;
 local int I;
 Candidates.SetSize(0);
 CorpseCandidates.SetSize(0);
 if(Body==None)return;
 ScanCount++;
 Reach=VSize(Body.ChassisHalfUU)+100+VSize(Body.Velocity)*FMin(DT,0.25);
 if(Broadphase==None)
 {
  foreach AllActors(class'HB2PawnBroadphase',Broadphase)break;
  if(Broadphase==None)Broadphase=Spawn(class'HB2PawnBroadphase');
 }
 if(Broadphase==None)return;
 Broadphase.Refresh();
 for(I=0;I<Broadphase.Pawns.Size();I++)
 {
  P=Broadphase.Pawns[I];
  if(!Body.CanCollideWithPawn(P))continue;
  if(VSize(P.Location-Body.Location)>Reach+FMax(P.CollisionHeight,P.CollisionRadius)+VSize(P.Velocity)*FMin(DT,0.25))continue;
  Candidates.Add(P);
 }
 RefreshCorpseCandidates(Reach);
}
function RefreshCorpseCandidates(float Reach)
{
 local int I;
 local CreatureCarcass C;
 if(!Body.bCarcassCrushEnabled || Broadphase==None)return;
 Broadphase.RefreshCarcasses();
 for(I=0;I<Broadphase.Carcasses.Size();I++)
 {
  C=Broadphase.Carcasses[I];
  if(Broadphase.EligibleCarcass(C) && VSize(C.Location-Body.Location)<=Reach+FMax(C.CollisionRadius,C.CollisionHeight))
   CorpseCandidates.Add(C);
 }
}
function vector WheelCenter(int I)
{
 return Body.Location+((Body.SuspensionAttachmentUU[I]+Body.SuspensionAxisBody[I]*Body.WheelLengthUUAt(I)) >> Body.Rotation);
}
function CaptureWheels()
{
 local int I;
 if(Body==None || !(Body.bWheelPawnContactEnabled || Body.bCarcassCrushEnabled))return;
 for(I=0;I<Body.WheelCount;I++)PreviousWheel[I]=WheelCenter(I);
}
function bool WheelOverlaps(Actor P,int I,out vector Hit)
{
 local vector A,B,D,Q,LocalP,F,R,U,Axle;
 local float T,Radius,Width,Steer;
 A=PreviousWheel[I];B=WheelCenter(I);D=B-A;
 T=FClamp(((P.Location-A) Dot D)/FMax(0.001,D Dot D),0,1);
 Hit=A+D*T;
 Radius=Body.WheelRadiusUU[I];Width=Body.WheelHalfWidthUU(I);
 if(Radius<=0)return False;
 Q=P.Location-Hit;
 GetAxes(Body.Rotation,F,R,U);
 Steer=0;
 if(I<2){Steer=Body.EffectiveSteerRad();if(Body.UsesSplitBulldog() || Body.bV143Steering)Steer=Body.V14WheelSteer(I,Steer);}
 Axle=R*Cos(Steer)-F*Sin(Steer);
 if(Abs(Q Dot Axle)>Width+P.CollisionRadius)return False;
 LocalP.X=FMax(0,Abs(Q Dot (F*Cos(Steer)+R*Sin(Steer)))-P.CollisionRadius);
 LocalP.Z=FMax(0,Abs(Q Dot U)-P.CollisionHeight);
 if(LocalP.X*LocalP.X+LocalP.Z*LocalP.Z>Radius*Radius)return False;
 return (Q Dot U)-P.CollisionHeight < -Radius*0.15;
}
function bool UnderbodyOverlaps(Pawn P)
{
 local vector Q;
 local float Bottom,Top;
 Q=(P.Location-Body.Location) << Body.Rotation;
 Bottom=-Body.ChassisHalfUU.Z;
 Top=Q.Z+P.CollisionHeight;
 return Abs(Q.X)<Body.ChassisHalfUU.X*0.90
  && Abs(Q.Y)<Body.ChassisHalfUU.Y*0.88
  && Q.Z-P.CollisionHeight<Bottom
  && Top>Bottom-Body.UnderbodyDepthUU && Q.Z<Bottom;
}
// P5: visual/damage contact only. No contact is submitted to Core3D.
function int CarcassDamageSlot(CreatureCarcass C)
{
 local int I,Free;
 Free=-1;
 for(I=0;I<32;I++)
 {
  if(PendingCorpse[I]==C)return I;
  if(Free<0 && (PendingCorpse[I]==None || PendingCorpse[I].bDeleteMe || PendingCorpse[I].bHidden))Free=I;
 }
 if(Free<0)Free=0;
 PendingCorpse[Free]=C;PendingDamage[Free]=0;
 return Free;
}
function ProcessCarcasses(vector StartUU)
{
 local int I,J,Slot,DamageI;
 local CreatureCarcass C;
 local vector Travel,Hit;
 local float Speed;
 if(Body==None || Role!=ROLE_Authority || !Body.bCarcassCrushEnabled || Broadphase==None || Body.bArmorDestroyed)return;
 Travel=Body.Location-StartUU;Travel.Z=0;
 Speed=VSize(Travel)/FMax(0.001,Body.FixedDt)/52.5;
 if(Speed<Body.CarcassCrushMinMps || VSize(Travel)<0.001)return;
 for(I=0;I<CorpseCandidates.Size();I++)
 {
  C=CorpseCandidates[I];
  if(!Broadphase.EligibleCarcass(C))continue;
  for(J=0;J<Body.WheelCount;J++)
  {
   if(!WheelOverlaps(C,J,Hit))continue;
   DamageI=0;Slot=CarcassDamageSlot(C);
   if(Speed>=Body.CarcassCrushInstantMps)
   {
    DamageI=Max(80,int(C.Mass*0.4)+2);
    PendingDamage[Slot]=0;
   }
   else
   {
    PendingDamage[Slot]+=Body.CarcassCrushDPS*Body.FixedDt;
    if(PendingDamage[Slot]>=8)
    {
     DamageI=int(PendingDamage[Slot]);
     PendingDamage[Slot]-=DamageI;
    }
   }
   if(DamageI>0)
   {
    CarcassHitCount++;
    Log("HB2_CARCASS_CRUSH corpse="$C.Class$" wheel="$J$" speed="$Speed$" damage="$DamageI);
    C.TakeDamage(DamageI,Body.CrushInstigator(),C.Location,vect(0,0,0),'Crushed');
   }
   break;
  }
 }
}
function ProcessStep(vector StartUU)
{
 local int I,J;
 local Pawn P;
 local vector N,Hit,D,Push,Before;
 local float T,Depth,Closing,Speed,Rate,TravelSpeed;
 local bool bWheel,bUnder;
 if(Body==None || Role!=ROLE_Authority || Body.bArmorDestroyed)return;
 D=Body.Location-StartUU;
 Speed=VSize(Body.Velocity)/52.5;
 TravelSpeed=Sqrt(D.X*D.X+D.Y*D.Y)/FMax(0.001,Body.FixedDt)/52.5;
 for(I=0;I<Candidates.Size();I++)
 {
  P=Candidates[I];
  if(!Body.CanCollideWithPawn(P))continue;
  bWheel=False;bUnder=False;Rate=0;
  if(Body.bWheelPawnContactEnabled)
   for(J=0;J<Body.WheelCount;J++)
    if(WheelOverlaps(P,J,Hit)){bWheel=True;break;}
  if(Body.bUnderbodyCrushEnabled)bUnder=UnderbodyOverlaps(P);
  if(bWheel){WheelHitCount++;if(TravelSpeed>=0.5)Rate=Body.WheelCrushDPS;}
  if(bUnder){UnderbodyHitCount++;if(TravelSpeed>=0.5)Rate=FMax(Rate,Body.UnderbodyCrushDPS);}
  if(Rate>0 && Body.bPawnCrushEnabled && !Body.CrushCooldownActive(P))
   Body.DamagePawnContact(P,Max(1,int(Rate*Body.CrushCooldownSec*(1+FMin(Speed/5,1)))),P.Location,vect(0,0,0),"tread");
  if(!Body.CanCollideWithPawn(P))continue;
  if(Body.bPawnSolverContactsEnabled && Body.bPawnCrushEnabled && !Body.ShouldSolvePawnContact(P)
   && Body.SweepPawnCylinder(StartUU,D,P,T,N,Depth))
  {
   Closing=-((Body.Velocity-P.Velocity) Dot N)/52.5;
   if(-(Body.Velocity Dot N)>Body.CrushEnterMps*52.5)Body.DamagePawnImpact(P,Closing,P.Location,N);
  }
  if(!Body.CanCollideWithPawn(P))continue;
  if(Body.bPawnBlockingEnabled && (!(bWheel || bUnder) || P.Mass>=80)
   && Body.SweepPawnCylinder(Body.Location,vect(0,0,0),P,T,N,Depth) && Depth>0.1)
  {
   Before=P.Location;
   Push=-N*FMin(Depth+1,64);
   P.Move(Push,P.Rotation);
   if(VSize(P.Location-Before)>0.1)BlockCount++;
  }
 }
 ProcessCarcasses(StartUU);
 if(Body.bDiagnosticLog && Level.TimeSeconds>=NextReport)
 {
  NextReport=Level.TimeSeconds+1;
  Log("HB2_PAWN_LAYER candidates="$Candidates.Size()$" scans="$ScanCount$" blocks="$BlockCount$" wheel="$WheelHitCount$" underbody="$UnderbodyHitCount);
 }
}
defaultproperties
{
 bHidden=True
 bStatic=False
 bCollideActors=False
 bCollideWorld=False
 bBlockActors=False
 bBlockPlayers=False
 RemoteRole=ROLE_None
}
