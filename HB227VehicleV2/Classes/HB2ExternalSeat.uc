class HB2ExternalSeat expands Info;
var HB2Body Body;
var PlayerPawn Driver;
var int LastAccepted;
var float LastInput,Gas,Steer,Brake;

function bool Bind(HB2Body B,PlayerPawn P)
{
 if(Role!=ROLE_Authority || B==None || P==None || P.Health<=0 || !B.bReady || B.CrushDriver!=None || B.ExternalSeat!=None)return False;
 if(VSize(B.Location-P.Location)>240 || !P.FastTrace(B.Location,P.Location))return False;
 Body=B;Driver=P;SetOwner(P);B.ExternalSeat=Self;B.Instigator=P;LastInput=Level.TimeSeconds;Brake=1;
 return True;
}
function bool Submit(PlayerPawn P,int Seq,float G,float S,float B)
{
 if(Role!=ROLE_Authority || Driver!=P || Body==None || Body.ExternalSeat!=Self || P.Health<=0 || Seq<=LastAccepted)return False;
 if(LastAccepted>0 && Level.TimeSeconds-LastInput<0.015)return False;
 LastAccepted=Seq;LastInput=Level.TimeSeconds;Gas=FClamp(G,-1,1);Steer=FClamp(S,-1,1);Brake=FClamp(B,0,1);
 return True;
}
function Step(float DT)
{
 if(Role!=ROLE_Authority || Body==None)return;
 if(Driver==None || Driver.bDeleteMe || Driver.Health<=0){Destroy();return;}
 if(LastAccepted==0 || Level.TimeSeconds-LastInput>0.25){Gas=0;Steer=0;Brake=1;}
 Body.ApplyDriverInput(Gas,Steer,Brake,DT);

 Driver.SetLocation(Body.DriverSeatLocation());
}
event Destroyed()
{
 if(Body!=None && Body.ExternalSeat==Self)
 {
  Body.ExternalSeat=None;
  if(Body.Instigator==Driver)Body.Instigator=None;
  Body.LastGas=0;Body.LastSteer=0;Body.LastBrake=1;Body.bDriverActive=False;
 }
 Body=None;Driver=None;Super.Destroyed();
}
defaultproperties
{
 bStatic=False
 bHidden=True
 RemoteRole=ROLE_None
}
