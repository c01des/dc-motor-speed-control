R=0.2;
L=1e-3;
j=0.021;
K=1.52;
Kf=0.01;

%mesure pour la modelisation du la machine
E=100;
b=65.72;
Tosc=0.02001;
Wosc=314.002;
a=24.41;

%determination des paramétre du modéle 
k=0.657;
D=1.368;
Wn=329.75;
z=0.305;

% creation de la fonction H(P)
Kp=49;
Ks=0.657;
z=0.303;
Wn=329.73;
p=tf('s');
H=Ks/(1+((2*z*p)/Wn)+(p/Wn)^2);
Bo=Kp*H;
margin(Bo);

% Regulateur (pi)

Kp=49;
Ks=0.657;
WC=45;
Ki=Kp*Wn;
z=0.303;
Wn=329.73;
p=tf('s');
H=Ks/(1+((2*z*p)/Wn)+(p/Wn)^2);
Bo=Kp*Ki*H;
margin(Bo);
