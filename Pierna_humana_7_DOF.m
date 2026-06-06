%Limpieza de pantalla
clear all
close all
clc

% P1x, P1y, P1z representan la traslación inicial P1 del diagrama
syms q1 q2 q3 q4 q5 q6 L1 L2 L3 P1x P1y P1z dq1 dq2 dq3 dq4 dq5 dq6 real

% MATRICES HOMOGÉNEAS SIMBÓLICAS RELATIVAS

H1 = [cos(q1) -sin(q1) 0 P1x; sin(q1) cos(q1) 0 P1y; 0 0 1 P1z; 0 0 0 1];
H2 = [1 0 0 0; 0 cos(q2) -sin(q2) 0; 0 sin(q2) cos(q2) 0; 0 0 0 1];
H3 = [cos(q3) 0 sin(q3) 0; 0 1 0 0; -sin(q3) 0 cos(q3) 0; 0 0 0 1];
H4 = [cos(q4) 0 sin(q4) 0; 0 1 0 0; -sin(q4) 0 cos(q4) -L1; 0 0 0 1];
H5 = [cos(q5) 0 sin(q5) 0; 0 1 0 0; -sin(q5) 0 cos(q5) -L2; 0 0 0 1];
H6 = [1 0 0 0; 0 cos(q6) -sin(q6) 0; 0 sin(q6) cos(q6) 0; 0 0 0 1];
H7 = [1 0 0 L3; 0 1 0 0; 0 0 1 0; 0 0 0 1];

% Matrices de Transformación Globales
T01 = H1;
T02 = T01 * H2;
T03 = T02 * H3;
T04 = T03 * H4;
T05 = T04 * H5;
T06 = T05 * H6;
T07 = T06 * H7;
T = T07;

% Orígenes de cada sistema
o0 = [0; 0; 0];
o1 = T01(1:3, 4);
o2 = T02(1:3, 4);
o3 = T03(1:3, 4);
o4 = T04(1:3, 4);
o5 = T05(1:3, 4);
o6 = T06(1:3, 4);
o7 = T07(1:3, 4);

% Ejes Z de cada sistema (para el cálculo de velocidades)
z0 = [0; 0; 1];
z1 = T01(1:3, 3);
z2 = T02(1:3, 3);
z3 = T03(1:3, 3);
z4 = T04(1:3, 3);
z5 = T05(1:3, 3);

% CINEMÁTICA DIFERENCIAL SIMBÓLICA (Vectores v y w)
w1 = z0 * dq1;
v1 = cross(z0, o1 - o0) * dq1;

w2 = w1 + z1 * dq2;
v2 = cross(z0, o2 - o0) * dq1 + cross(z1, o2 - o1) * dq2;

w3 = w2 + z2 * dq3;
v3 = cross(z0, o3 - o0) * dq1 + cross(z1, o3 - o1) * dq2 + cross(z2, o3 - o2) * dq3;

w4 = w3 + z3 * dq4;
v4 = cross(z0, o4 - o0) * dq1 + cross(z1, o4 - o1) * dq2 + cross(z2, o4 - o2) * dq3 + cross(z3, o4 - o3) * dq4;

w5 = w4 + z4 * dq5;
v5 = cross(z0, o5 - o0) * dq1 + cross(z1, o5 - o1) * dq2 + cross(z2, o5 - o2) * dq3 + cross(z3, o5 - o3) * dq4 + cross(z4, o5 - o4) * dq5;

w6 = w5 + z5 * dq6;
v6 = cross(z0, o6 - o0) * dq1 + cross(z1, o6 - o1) * dq2 + cross(z2, o6 - o2) * dq3 + cross(z3, o6 - o3) * dq4 + cross(z4, o6 - o4) * dq5 + cross(z5, o6 - o5) * dq6;


w7 = w6;
v7 = cross(z0, o7 - o0) * dq1 + cross(z1, o7 - o1) * dq2 + cross(z2, o7 - o2) * dq3 + cross(z3, o7 - o3) * dq4 + cross(z4, o7 - o4) * dq5 + cross(z5, o7 - o5) * dq6;

% Impresión de resultados simbólicos
disp('Matrices Homogéneas Simbólicas Relativas:')
disp('H1 ='), disp(H1), disp('H2 ='), disp(H2), disp('H3 ='), disp(H3)
disp('H4 ='), disp(H4), disp('H5 ='), disp(H5), disp('H6 ='), disp(H6), disp('H7 ='), disp(H7)
disp('Matriz de Transformación Global T (Hasta el pie X7):')
disp(simplify(T))

disp('Vectores de Velocidad para el Efector Final:')
disp('v7 ='), disp(simplify(v7))
disp('w7 ='), disp(simplify(w7))


% ANIMACIÓN Y CÁLCULO NUMÉRICO
% Parámetros articulares de ejemplo
q1 = 0; q2 = 0; q3 = pi/6; q4 = -pi/4; q5 = pi/12; q6 = 0;
% Longitudes de los segmentos
P1x = 2; P1y = 0; P1z = -2; % Vector al centro de la cadera
L1 = 4; L2 = 4; L3 = 1;    
% Calculamos las matrices de transformación homogénea numéricas
H0 = SE3;                             
H1_num = SE3([P1x P1y P1z]) * SE3(rotz(q1), [0 0 0]);
H2_num = SE3(rotx(q2), [0 0 0]);
H3_num = SE3(roty(q3), [0 0 0]);
H4_num = SE3(roty(q4), [0 0 -L1]);
H5_num = SE3(roty(q5), [0 0 -L2]);
H6_num = SE3(rotx(q6), [0 0 0]);
H7_num = SE3([L3 0 0]); 

H0_1 = H0 * H1_num;
H1_2 = H0_1 * H2_num;
H2_3 = H1_2 * H3_num;
H3_4 = H2_3 * H4_num;
H4_5 = H3_4 * H5_num;
H5_6 = H4_5 * H6_num;
H6_7 = H5_6 * H7_num; 

% Coordenadas para graficar los eslabones (de 0 hasta 7)
x = [H0.t(1) H0_1.t(1) H1_2.t(1) H2_3.t(1) H3_4.t(1) H4_5.t(1) H5_6.t(1) H6_7.t(1)];
y = [H0.t(2) H0_1.t(2) H1_2.t(2) H2_3.t(2) H3_4.t(2) H4_5.t(2) H5_6.t(2) H6_7.t(2)];
z = [H0.t(3) H0_1.t(3) H1_2.t(3) H2_3.t(3) H3_4.t(3) H4_5.t(3) H5_6.t(3) H6_7.t(3)];

figure;
plot3(x, y, z, '-o', 'LineWidth', 2, 'MarkerSize', 6); 
axis([-5 5 -5 5 -12 2]); grid on; hold on;
xlabel('X0'); ylabel('Y0'); zlabel('Z0');

% Graficamos la trama absoluta o global 
trplot(H0, 'rgb', 'axis', [-5 5 -5 5 -12 2], 'length', 1.5)

% Animaciones paso a paso
pause; tranimate(H0, H0_1, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H0_1, H1_2, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H1_2, H2_3, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H2_3, H3_4, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H3_4, H4_5, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H4_5, H5_6, 'rgb', 'axis', [-5 5 -5 5 -12 2])
pause; tranimate(H5_6, H6_7, 'rgb', 'axis', [-5 5 -5 5 -12 2]) 
disp('Matriz de transformación homogénea global final hasta X7 (H6_7):')
disp(H6_7)