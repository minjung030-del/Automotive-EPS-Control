
%% EPS Multi-Step Reference Tracking
if ~exist('BATCH_MODE', 'var') || ~BATCH_MODE
    clear; clc; close all;
end

folder = fileparts(mfilename('fullpath'));
if isempty(folder), folder = pwd; end
run(fullfile(fileparts(folder),'params_eps.m'));

%% 1. Load Designed PI + Lead Controller
src = 'eps_simulink';
load_system(fullfile(folder,[src '.slx']));

blk = [src '/PI_Lead_Controller'];
nc = eval(get_param(blk,'Numerator'));
dc = eval(get_param(blk,'Denominator'));
C = minreal(tf(nc,dc),1e-7);

% Extract controller parameters
z = zero(C);
p = pole(C);

assert(numel(z)==2 && all(real(z)<0) && ...
       all(abs(imag(z))<1e-6), ...
       'Check PI + Lead controller zeros.');

assert(any(abs(p)<1e-6) && ...
       sum(abs(p)>1e-6)==1, ...
       'Check PI + Lead controller poles.');

wi = min(abs(z));
wz = max(abs(z));
wp = max(abs(p));

% C(s) = K(1+wi/s)(1+s/wz)/(1+s/wp)
Lead = minreal(C*tf([1 0],[1 wi]),1e-7);
K = dcgain(Lead);
alpha = wp/wz;

Kaw = 2;

%% 2. Multi-Step Reference
dt = 0.001;
changeTimes = 0:6;
refValues = [0 0.1 0.2 -0.1 -0.2 0];

t = (0:dt:6)';
r = zeros(size(t));

for k = 1:numel(refValues)
    r(t>=changeTimes(k)) = refValues(k);
end

%% 3. Plant State-Space Model
[A,B,Cp,Dp] = ssdata(ss(Gp));
assert(all(abs(Dp(:))<1e-12), ...
    'Plant must be strictly proper.');

n = size(A,1);
N = numel(t);

Y = zeros(N,3);
U = zeros(N,3);
Uraw = zeros(N,3);
M = zeros(3,5);

opts = odeset('RelTol',1e-7, ...
              'AbsTol',1e-9,'MaxStep',dt);

%% 4. Three-Case Simulation
for c = 1:3

    useSat = (c>=2);
    useAW = (c==3);
    x0 = zeros(n+2,1);

    for k = 1:numel(refValues)

        t0 = changeTimes(k);
        t1 = changeTimes(k+1);
        ref = refValues(k);

        tk = (t0:dt:t1)';

        [~,xk] = ode45(@(tt,x) dynamics( ...
            x,ref,A,B,Cp,K,wi,wp,alpha, ...
            Vmax,Kaw,useSat,useAW),tk,x0,opts);

        idx = round(tk/dt)+1;

        % Remove duplicated boundary sample
        if k>1
            idx = idx(2:end);
            xk = xk(2:end,:);
        end

        for j = 1:numel(idx)
            [~,Y(idx(j),c),U(idx(j),c),Uraw(idx(j),c)] = ...
                dynamics(xk(j,:)',ref,A,B,Cp, ...
                K,wi,wp,alpha,Vmax,Kaw,useSat,useAW);
        end

        x0 = xk(end,:)';
    end

    %% Performance Metrics
    maxV = max(abs(U(:,c)));

    if useSat
        satTime = sum(abs(Uraw(:,c))>Vmax+1e-8)*dt;
    else
        satTime = 0;
    end

    finalErr = abs(r(end)-Y(end,c));

    Ts = zeros(5,1);
    OS = zeros(5,1);

    for k = 2:numel(refValues)

        idx = t>=changeTimes(k) & ...
              t<changeTimes(k+1);

        tk = t(idx)-changeTimes(k);
        yk = Y(idx,c);

        delta = refValues(k)-refValues(k-1);
        ref = refValues(k);

        OS(k-1) = max(0,max(sign(delta)*(yk-ref))) ...
                  /abs(delta)*100;

        tol = 0.02*abs(delta);
        last = find(abs(yk-ref)>tol,1,'last');

        if isempty(last)
            Ts(k-1) = 0;
        elseif last==numel(tk)
            Ts(k-1) = NaN;
        else
            Ts(k-1) = tk(last+1);
        end
    end

    M(c,:) = [maxV,satTime,finalErr, ...
              max(Ts),max(OS)];
end

%% 5. Command Window Results
fprintf('\n========== Multi-Step Tracking Comparison ==========\n');
fprintf('Controller loaded from: %s\n',src);
fprintf('K = %.4f | wi = %.4f | wz = %.4f | wp = %.4f\n', ...
    K,wi,wz,wp);
fprintf('Kaw = %.1f | Voltage Limit = +/-%.0f V\n\n', ...
    Kaw,Vmax);

names = {'Max Voltage [V]', ...
         'Saturation Time [s]', ...
         'Final Error [rad]', ...
         'Worst Settling [s]', ...
         'Max Overshoot [%]'};

fprintf('%-24s %12s %12s %12s\n', ...
    'Metric','Case 1','Case 2','Case 3');
fprintf('%s\n',repmat('-',1,64));

for j = 1:5
    fprintf('%-24s %12.5f %12.5f %12.5f\n', ...
        names{j},M(1,j),M(2,j),M(3,j));
end

%% 6. Figures
styles = {'b-','r--','g-.'};
labels = {'Case 1','Case 2','Case 3'};

% Steering angle
figure('Name','Multi-Step Steering Angle','Color','w');
stairs(t,r,'k--','LineWidth',1.5);
hold on;

for c = 1:3
    plot(t,Y(:,c),styles{c},'LineWidth',1.3);
end

grid on; xlim([0 6]);
xlabel('Time [s]');
ylabel('Steering Angle [rad]');
title('Multi-Step Reference Tracking');
legend([{'Reference'},labels],'Location','best');

% Tracking error
figure('Name','Multi-Step Tracking Error','Color','w');
hold on;

for c = 1:3
    plot(t,r-Y(:,c),styles{c},'LineWidth',1.3);
end

yline(0,'k:');
grid on; xlim([0 6]);
xlabel('Time [s]');
ylabel('Tracking Error [rad]');
title('Multi-Step Tracking Error');
legend(labels,'Location','best');

% Applied voltage
figure('Name','Multi-Step Control Voltage','Color','w');
hold on;

for c = 1:3
    plot(t,U(:,c),styles{c},'LineWidth',1.3);
end

yline(Vmax,'k:','+12 V');
yline(-Vmax,'k:','-12 V');

grid on; xlim([0 6]);
xlabel('Time [s]');
ylabel('Applied Voltage [V]');
title('Multi-Step Control Voltage');
legend(labels,'Location','best');

%% 7. Controller and Plant Dynamics
function [dx,y,u,uRaw] = dynamics( ...
    x,ref,A,B,Cp,K,wi,wp,alpha, ...
    Vmax,Kaw,useSat,useAW)

    n = size(A,1);

    xp = x(1:n);
    xLead = x(n+1);
    xI = x(n+2);

    y = Cp*xp;
    e = ref-y;

    % Lead compensator
    v = alpha*e+(1-alpha)*xLead;
    dxLead = wp*(e-xLead);

    % Controller output
    uRaw = K*(v+xI);

    % Voltage saturation
    if useSat
        u = min(max(uRaw,-Vmax),Vmax);
    else
        u = uRaw;
    end

    % Integrator with back-calculation
    dxI = wi*v;

    if useAW
        dxI = dxI+(Kaw/K)*(u-uRaw);
    end

    % Plant dynamics
    dx = [A*xp+B*u;dxLead;dxI];
end
