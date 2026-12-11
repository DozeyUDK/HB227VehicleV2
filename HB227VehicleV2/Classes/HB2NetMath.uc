class HB2NetMath extends Object;

static final function float AngleDelta(float A,float B,float Period)
{
 local float D;
 D=A-B;
 while(D>Period*0.5)D-=Period;
 while(D< -Period*0.5)D+=Period;
 return D;
}
static final function rotator BlendQuat(float AW,vector AV,float BW,vector BV,float T)
{
 local float W,N,D;
 local vector V,X,Y,Z;
 D=AW*BW+(AV dot BV);
 if(D<0){BW=-BW;BV=-BV;}
 T=FClamp(T,0,1);
 W=AW+(BW-AW)*T;V=AV+(BV-AV)*T;
 N=Sqrt(W*W+(V dot V));
 if(N<0.0001)return rot(0,0,0);
 W/=N;V/=N;
 X.X=1-2*(V.Y*V.Y+V.Z*V.Z);
 X.Y=2*(V.X*V.Y+W*V.Z);
 X.Z=2*(V.X*V.Z-W*V.Y);
 Y.X=2*(V.X*V.Y-W*V.Z);
 Y.Y=1-2*(V.X*V.X+V.Z*V.Z);
 Y.Z=2*(V.Y*V.Z+W*V.X);
 Z=X Cross Y;
 return OrthoRotation(X,Y,Z);
}
static final function vector PredictOffset(vector Vel,rotator R,float Gas,float Brake,float Age)
{
 local vector F,Offset;
 Age=FClamp(Age,0,0.12);
 F=vector(R);F.Z=0;F=Normal(F);
 Offset=Vel*Age+F*Gas*120*Age*Age;
 Offset*=1-FClamp(Brake,0,1)*Age*3;
 if(VSize(Offset)>96)Offset=Normal(Offset)*96;
 return Offset;
}
