function result = fit_position_model(trainingFile, validationFile, node)
% Fit a simple discrete closed-loop position model and simulate an independent run.
% Use two separately captured D12 files, same node/configuration/qualified period.
% This identifies command-to-position response, not torque/inertia/friction.
assert(~strcmp(string(trainingFile),string(validationFile)), 'Independent run required');
A = selectRun(trainingFile,node); B = selectRun(validationFile,node);
Ts = median(diff(A.t_s)); Tv = median(diff(B.t_s));
assert(Ts>0 && abs(Tv-Ts) <= 0.05*Ts, 'Sample periods differ');
assert(max(abs(diff(A.t_s)-Ts)) < 0.25*Ts && max(abs(diff(B.t_s)-Tv)) < 0.25*Tv, 'Timing irregular: use timestamp-aware identification');
% u(k) was released by previous SYNC; feedback at k precedes new SYNC.
X = [A.actual_rad(1:end-1), A.applied_command_rad(2:end), ones(height(A)-1,1)];
y = A.actual_rad(2:end);
assert(rank(X)==3 && std(A.applied_command_rad)>0, 'Insufficient excitation');
th = X\y;
assert(abs(th(1))<1, 'First-order fit is unstable; do not deploy');
yhat=zeros(height(B),1); yhat(1)=B.actual_rad(1);
for k=2:height(B), yhat(k)=th(1)*yhat(k-1)+th(2)*B.applied_command_rad(k)+th(3); end
err=B.actual_rad-yhat;
result=struct('Ts',Ts,'a',th(1),'b',th(2),'offset',th(3),'validationRMSE_rad',sqrt(mean(err.^2)),'validationMaxError_rad',max(abs(err)));
figure; plot(B.t_s,B.applied_command_rad, B.t_s,B.actual_rad, B.t_s,yhat,'--'); grid on;
xlabel('Time (s)'); ylabel('Output joint angle (rad)'); legend('Applied command','Measured','Independent simulation');
disp(result); % compare against predeclared acceptance thresholds, not automatic PASS
end
function T=selectRun(file,node)
T=readtable(file); T=T(T.node==node,:);
assert(height(T)>=20 && all(T.valid==1) && all(isfinite(T.applied_command_rad)) && all(isfinite(T.actual_rad)) && all(diff(T.t_s)>0) && all(diff(T.cycle)==1),'Invalid or incomplete samples');
end
