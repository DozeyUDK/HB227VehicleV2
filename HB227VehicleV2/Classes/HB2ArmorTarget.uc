class HB2ArmorTarget extends Actor;
var HB2Body Vehicle;
var bool bProbeOnly;
function TakeDamage(int Damage,Pawn EventInstigator,vector HitLocation,vector Momentum,name DamageType)
{
 if(Vehicle!=None && !bProbeOnly)
  Vehicle.TakeDamage(Damage,EventInstigator,HitLocation,Momentum,DamageType);
}
singular event Touch(Actor Other)
{
 if(Vehicle!=None && !bProbeOnly && Other.IsA('BigRock'))
  ReflectRock(Projectile(Other));
}
function bool ReflectRock(Projectile R)
{
 local vector N,V,D;
 local float Approach;
 if(R==None || R.bDeleteMe || Vehicle==None || Role!=ROLE_Authority) return False;
 D=R.Location-Location;
 if(VSize(D)<0.1) D=-R.Velocity;
 N=Normal(D);
 V=R.Velocity-Vehicle.Velocity;
 Approach=V dot N;
 if(Approach>=0) return False;
 R.Velocity=Vehicle.Velocity+(V-2.0*Approach*N)*0.72;
 R.Speed=VSize(R.Velocity);
 R.SetPhysics(PHYS_Falling);
 Log("HB2_ROCK_BOUNCE speed="$R.Speed$" approach="$Approach);
 return True;
}
defaultproperties
{
 bHidden=True
 DrawType=DT_None
 bStatic=False
 bMovable=True
 bCollideActors=False
 bCollideWorld=False
 bBlockActors=False
 bBlockPlayers=False
 bProjTarget=True
 bBlockZeroExtentTraces=True
 bBlockNonZeroExtentTraces=True
 Physics=PHYS_None
 RemoteRole=ROLE_None
}
