function T = run_all(fullReport)
%RUN_ALL Rebuild the common comparison, and by default all detailed studies.
% run_all(false) skips the legacy study exports and needs only base MATLAB.
if nargin<1, fullReport = true; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root,'matlab')),fullfile(root,'models'),fullfile(root,'tests'));
res = fullfile(root,'results'); tab = fullfile(root,'report','tables');
if ~isfolder(res), mkdir(res); end
p = params(); pc = validate_plant(p); assert(pc.pass);
pid = pid_design(p); validate_pid(pid);
nominal = {[],pid,lqr_design(p),mpc_design(p)};
assert(norm(nominal{3}.K-nominal{4}.linear.K)<1e-6*norm(nominal{3}.K));
[selected,sweep] = select_controllers(p,nominal);
writetable(sweep,fullfile(tab,'tuning_sweep.csv'));
disp(sweep(sweep.Selected,:))
% Construct holdout roads only after locking the winning indices.
roads = struct('mild',make_bump(p,struct('height',p.test.mild_height)), ...
    'bump',make_bump(p),'stress',make_bump(p,struct('height',p.test.big_bump_height)), ...
    'random',make_random_road(p,p.road.seed_eval));
for v = p.course.speeds
    roads.(sprintf('course%d',v)) = make_course(p,p.road.seed_eval,v);
end
rows = {}; logs = struct();
for mode = ["shared","individual"]
    if mode=="shared", cs = nominal; else, cs = selected; end
    for factor = p.test.mass_factors
        pk = p; pk.ms = p.ms*factor; pk.static_load = (pk.ms+pk.mu)*pk.g;
        for key = string(fieldnames(roads))'
            if mode=="individual" && ~startsWith(key,"course"), continue; end
            if key=="mild" && factor~=1, continue; end
            r = roads.(key);
            windows = [0 r.t(end)]; labels = {'full'}; speed = NaN;
            if isfield(r.meta,'speed'), speed = r.meta.speed; end
            if isfield(r.meta,'windows')
                windows = [windows;r.meta.windows]; labels = [labels r.meta.sections];
            end
            for j = 1:4
                L = run_test(cs{j},r,pk,struct('tag',char(mode)));
                if factor==1 && mode=="shared", logs.(key){j} = L; end
                for k = 1:numel(labels)
                    m = compute_metrics(L,pk,windows(k,:));
                    rows(end+1,:) = {char(mode),char(key),labels{k},windows(k,1),windows(k,2), ...
                        speed,L.meta.seed,pk.ms,L.meta.controller,m};
                end
            end
        end
    end
end
a = run_test(pid,roads.stress,p,struct('antiwindup',false));
rows(end+1,:) = {'no_aw','stress','full',0,a.t(end),NaN,NaN,p.ms,'pid',compute_metrics(a,p)};
logs.no_aw = a;
T = [cell2table(rows(:,1:9),'VariableNames',{'Design','Road','Window','Start_s','End_s', ...
    'Speed_m_s','Seed','Mass_kg','Controller'}), struct2table(vertcat(rows{:,10}))];
writetable(T,fullfile(tab,'comparison.csv'));
write_comparison_table(T,p,tab);
F = frequency_study(p,nominal,tab);
tuningRoad = make_course(p,p.road.seed_tuning,p.road.speed);
save(fullfile(res,'comparison.mat'),'p','roads','tuningRoad','logs','T','F','sweep');
make_figures(res,p);
if fullReport
    PID_Group(pid);
    run_simulink_pid();
    MPC_Group(nominal{4});
    mpc_cost_sensitivity();
end
fprintf('Completed %d comparison rows.\n',height(T));
end
