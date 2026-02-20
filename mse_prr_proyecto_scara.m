clear all
clc
close all
%% Direct Kinematic Model

%% Variables

b1=5;      %brazo1(tamaño)
b2=100;      %brazo2(tamaño)
b3=100;      %brazo3(tamaño)
altura=285;  % articulacion prismatica : altura prismatico
theta1=0;  % primera articulacion revoluta
theta2=0; % segunda articulacion revoluta

% DH Matrix - DH=[a_ij alpha_ij s_j theta_j] # esta es la matriz de los
% paramos que sacamos al realixar dh

DH=[   0   deg2rad(0)  altura       deg2rad(0);         % Cada fila corresponde a la transformación homogénea T_0^1
      b1   deg2rad(0)       0  deg2rad(theta1);         % Transformación T_1^2
      b2   deg2rad(0)       0  deg2rad(theta2);         % Transformación T_2^3
      b3   deg2rad(0)       0       deg2rad(0)    ];    % Marco final (sin transformación adicional)

frame=size(DH,1);% el menos elimina el marco de final(marco auxiliar) 
%Recontruye la matriz homogenea 4*4
for i=1:frame
    T_ij(:,:,i)=T_DH(DH(i,1),DH(i,2),DH(i,3),DH(i,4));
end

T(:,:,1)=T_ij(:,:,1); % ya definimos la tranformacion T_0^1

for i=1:frame-1 %Aqui ya realizamos la tranfromaciones acumulada(encadenamiento de transformaciones homogéneas)
    T(:,:,i+1)=T(:,:,i)*T_ij(:,:,i+1);
end

T

%% Graph

% Define the Fixed Frame
hf=figure(1); % nos define la figura que creamos la numero 1 
set(hf,'position',[1020         357         476         393])% set modifica las propuedes de un objeto grafico que ya tengamos 
% Unit vectors scale factor(visual)
L=30; 
% aqui dibujos los ejes cordenados con la escala que le definos y lo
% graficamos 
h_ejexF=plot3([0 L],[0 0],[0 0],'r','linewidth',2.5); % dibujo los ejer cordenados plot3(x,y,z)
hold on 
h_ejeyF=plot3([0 0],[0 L],[0 0],'g','linewidth',2.5);
hold on
h_ejezF=plot3([0 0],[0 0],[0 L],'b','linewidth',2.5);
hold on

axis equal
axis([-50 250 -150 150 0 300]) % definimos los graficos 3D
grid on
xlabel('X [-]')
ylabel('Y [-]')
zlabel('Z [-]')
view(27,37) % definimos una vista


% Mobile Coordinate System Based on DoF
%Creamos los ejes de todos los sistemas de coordenadas móviles del robot
for i=1:frame
    h_ejexM(i,1)=plot3([0 0],[0 0],[0 0],'r','linewidth',2);
    hold on
    h_ejeyM(i,1)=plot3([0 0],[0 0],[0 0],'g','linewidth',2);
    hold on
    h_ejezM(i,1)=plot3([0 0],[0 0],[0 0],'b','linewidth',2);
end

% Points Matrix on {j} # es un molde de un sistema de coordenadas
Mp=[0,0,0,1;  % origen
    L,0,0,1;  % eje x
    0,L,0,1;  % eje y
    0,0,L,1]; % eje z

% Points Matrix on {0}
for k=1:frame
    for i=1:4
        Mp_T(i,:,k)=(T(:,:,k)*Mp(i,:)')';
    end
end
%puntos locales → puntos globales

%
% Plot each Coordinate System in the Global Frame
for k=1:frame
    set(h_ejexM(k,1),'xdata',[Mp_T(1,1,k) Mp_T(2,1,k)],...
                     'ydata',[Mp_T(1,2,k) Mp_T(2,2,k)],...
                     'zdata',[Mp_T(1,3,k) Mp_T(2,3,k)])

    set(h_ejeyM(k,1),'xdata',[Mp_T(1,1,k) Mp_T(3,1,k)],...
                     'ydata',[Mp_T(1,2,k) Mp_T(3,2,k)],...
                     'zdata',[Mp_T(1,3,k) Mp_T(3,3,k)])

    set(h_ejezM(k,1),'xdata',[Mp_T(1,1,k) Mp_T(4,1,k)],...
                     'ydata',[Mp_T(1,2,k) Mp_T(4,2,k)],...
                     'zdata',[Mp_T(1,3,k) Mp_T(4,3,k)])
end

%% Transform tipo Denavit-Hartemberg
function T_ij=T_DH(a_ij,alpha_ij,s_i,theta_i)

T_ij =[               cos(theta_i),              -sin(theta_i),              0,               a_ij;
        cos(alpha_ij)*sin(theta_i), cos(alpha_ij)*cos(theta_i), -sin(alpha_ij), -s_i*sin(alpha_ij);
        sin(alpha_ij)*sin(theta_i), sin(alpha_ij)*cos(theta_i),  cos(alpha_ij),  s_i*cos(alpha_ij);
                          0,                          0,              0,                  1];
end
