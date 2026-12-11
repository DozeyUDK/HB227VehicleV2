class HB2PawnBroadphase expands Info;
var array<Pawn> Pawns;
var array<CreatureCarcass> Carcasses;
var float NextCarcassScan;
var int CarcassScanCount;
var float LastScanTime;
var int ScanCount;
function Refresh()
{
 local Pawn P;
 if(ScanCount>0 && LastScanTime==Level.TimeSeconds)return;
 LastScanTime=Level.TimeSeconds;
 ScanCount++;
 Pawns.SetSize(0);
 for(P=Level.PawnList;P!=None;P=P.NextPawn)
  if(!P.bDeleteMe && P.Health>0 && P.bCollideActors)Pawns.Add(P);
}
function bool EligibleCarcass(CreatureCarcass C)
{
 return C!=None && !C.bDeleteMe && !C.bHidden && !C.bStatic && !C.bPermanent
  && !C.IsInState('Dying') && !C.IsInState('Gibbing') && !C.IsInState('Corroding');
}
function RefreshCarcasses()
{
 local CreatureCarcass C;
 if(CarcassScanCount>0 && Level.TimeSeconds<NextCarcassScan)return;
 NextCarcassScan=Level.TimeSeconds+0.15;
 CarcassScanCount++;
 Carcasses.SetSize(0);
 // Non-colliding corpses are intentionally included, CreatureChunks are not.
 foreach AllActors(class'CreatureCarcass',C)
  if(EligibleCarcass(C))Carcasses.Add(C);
}
defaultproperties
{
 bHidden=True
 bStatic=False
 RemoteRole=ROLE_None
}
