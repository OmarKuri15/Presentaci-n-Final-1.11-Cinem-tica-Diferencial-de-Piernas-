%Limpieza de pantalla
clear all
close all
clc

syms q1 q2 q3 q4 L1 L2 L3 L4 dq1 dq2 dq3 dq4 real

% MATRICES HOMOGÉNEAS SIMBÓLICAS RELATIVAS
H1 = [ cos(q1), 0,  sin(q1),    0; 
       sin(q1), 0, -cos(q1),    0; 
             0, 1,        0,   L1; 
             0, 0,        0,    1];

H2 = [ cos(q2), -sin(q2), 0, L2*cos(q2); 
       sin(q2),  cos(q2), 0, L2*sin(q2); 
             0,        0, 1,          0; 
             0,        0, 0,          1];

H3 = [ cos(q3), -sin(q3), 0, L3*cos(q3); 
       sin(q3),  cos(q3), 0, L3*sin(q3); 
             0,        0, 1,          0; 
             0,        0, 0,          1];

H4 = [ cos(q4), -sin(q4), 0, L4*cos(q4); 
       sin(q4),  cos(q4), 0, L4*sin(q4); 
             0,        0, 1,          0; 
             0,        0, 0,          1];

% Matrices de Transformación Globales
T01 = H1;
T02 = T01 * H2;
T03 = T02 * H3;
T04 = T03 * H4;
T = T04;

% Orígenes de cada sistema
o0 = [0; 0; 0];
o1 = T01(1:3, 4);
o2 = T02(1:3, 4);
o3 = T03(1:3, 4);
o4 = T04(1:3, 4);

% Ejes Z de cada sistema (para el cálculo de velocidades)
z0 = [0; 0; 1];
z1 = T01(1:3, 3);
z2 = T02(1:3, 3);
z3 = T03(1:3, 3);

% CINEMÁTICA DIFERENCIAL SIMBÓLICA (Vectores v y w)
w1 = z0 * dq1;
v1 = cross(z0, o1 - o0) * dq1;

w2 = w1 + z1 * dq2;
v2 = cross(z0, o2 - o0) * dq1 + cross(z1, o2 - o1) * dq2;

w3 = w2 + z2 * dq3;
v3 = cross(z0, o3 - o0) * dq1 + cross(z1, o3 - o1) * dq2 + cross(z2, o3 - o2) * dq3;

w4 = w3 + z3 * dq4;
v4 = cross(z0, o4 - o0) * dq1 + cross(z1, o4 - o1) * dq2 + cross(z2, o4 - o2) * dq3 + cross(z3, o4 - o3) * dq4;

% Impresión de resultados simbólicos
disp('Matrices Homogéneas Simbólicas Relativas:')
disp('H1 ='), disp(H1), disp('H2 ='), disp(H2)
disp('H3 ='), disp(H3), disp('H4 ='), disp(H4)

disp('Matriz de Transformación Global T:')
disp(simplify(T))

disp('Vectores de Velocidad para el Efector Final:')
disp('v4 ='), disp(simplify(v4))
disp('w4 ='), disp(simplify(w4))

% ANIMACIÓN Y CÁLCULO NUMÉRICO

% Parámetros articulares de ejemplo
q1 = 0; q2 = pi/6; q3 = -pi/6; q4 = pi/6;

% Longitudes de los segmentos
L1 = 4; L2 = 3; L3 = 3; L4 = 2;

% Calculamos las matrices de transformación homogénea numéricas
H0 = SE3;                             

H1_num = SE3([ cos(q1), 0,  sin(q1),    0; 
               sin(q1), 0, -cos(q1),    0; 
                     0, 1,        0,   L1; 
                     0, 0,        0,    1]);

H2_num = SE3([ cos(q2), -sin(q2), 0, L2*cos(q2); 
               sin(q2),  cos(q2), 0, L2*sin(q2); 
                     0,        0, 1,          0; 
                     0,        0, 0,          1]);

H3_num = SE3([ cos(q3), -sin(q3), 0, L3*cos(q3); 
               sin(q3),  cos(q3), 0, L3*sin(q3); 
                     0,        0, 1,          0; 
                     0,        0, 0,          1]);

H4_num = SE3([ cos(q4), -sin(q4), 0, L4*cos(q4); 
               sin(q4),  cos(q4), 0, L4*sin(q4); 
                     0,        0, 1,          0; 
                     0,        0, 0,          1]);

H0_1 = H0 * H1_num;
H1_2 = H0_1 * H2_num;
H2_3 = H1_2 * H3_num;
H3_4 = H2_3 * H4_num;

% Coordenadas para graficar los eslabones (de 0 hasta 4)
x = [H0.t(1) H0_1.t(1) H1_2.t(1) H2_3.t(1) H3_4.t(1)];
y = [H0.t(2) H0_1.t(2) H1_2.t(2) H2_3.t(2) H3_4.t(2)];
z = [H0.t(3) H0_1.t(3) H1_2.t(3) H2_3.t(3) H3_4.t(3)];

figure;
plot3(x, y, z, '-o', 'LineWidth', 2, 'MarkerSize', 6); 
axis([-2 10 -5 5 0 8]); grid on; hold on;
xlabel('X0'); ylabel('Y0'); zlabel('Z0'); view(135, 30);

% Graficamos la trama absoluta o global 
trplot(H0, 'rgb', 'axis', [-2 10 -5 5 0 8], 'length', 1.5)

% Animaciones paso a paso
pause; tranimate(H0, H0_1, 'rgb', 'axis', [-2 10 -5 5 0 8])
pause; tranimate(H0_1, H1_2, 'rgb', 'axis', [-2 10 -5 5 0 8])
pause; tranimate(H1_2, H2_3, 'rgb', 'axis', [-2 10 -5 5 0 8])
pause; tranimate(H2_3, H3_4, 'rgb', 'axis', [-2 10 -5 5 0 8])

disp('Matriz de transformación homogénea global final (H3_4):')
disp(H3_4)