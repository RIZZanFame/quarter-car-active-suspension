function T = validate_lqr_comfort(extraSeeds,masses)
%VALIDATE_LQR_COMFORT Run all masses on the reference roads with fixed K.
% P2 review draft. T contains one row per seed, mass and road.
% Supply masses in kg to replace the standard payload grid.
% Optional extra seeds are diagnostic. Report every failure, even when
% invalid post-contact motion cannot be interpreted physically.
if nargin<1, extraSeeds = []; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root,'matlab')),fullfile(root,'tests'));
p = params();
if nargin<2 || isempty(masses), masses = p.ms*p.test.mass_factors; end
validateattributes(masses,{'numeric'},{'vector','real','finite','positive'});
c = lqr_comfort(p);
v = p.test.multipliers(2,:);
old = lqr_design(p,weights(p,'Travel',v(1),'Comfort',v(2),'Tyre',v(3),'Force',v(4)));
assert(c.evidence.controllable && c.evidence.closed_loop_stable)
rows = {};
for seed = [p.road.seed_eval, extraSeeds(:)']
    roads = struct();
    if seed==p.road.seed_eval
        roads.mild = make_bump(p,struct('height',p.test.mild_height));
        roads.bump = make_bump(p);
        roads.stress = make_bump(p,struct('height',p.test.big_bump_height));
    end
    roads.random = make_random_road(p,seed);
    roads.randomBumps = make_random_road(p,seed,struct('bumps',true));
    for speed = p.course.speeds
        roads.(sprintf('course%d',speed)) = make_course(p,seed,speed);
    end
    for mass = masses(:)'
        pk = p; pk.ms = mass; pk.static_load = (pk.ms+pk.mu)*pk.g;
        plant = build_plant(pk);
        D = expm(c.Ts*[plant.A plant.B; zeros(1,5)]);
        rho = max(abs(eig(D(1:4,1:4)-D(1:4,5)*c.K)));
        assert(rho<1,'Unstable local linearisation');
        for key = string(fieldnames(roads))'
            r = roads.(key);
            y = run_test(c,r,pk);
            m = compute_metrics(y,pk);
            previous = NaN;
            if seed==p.road.seed_eval
                b = compute_metrics(run_test(old,r,pk),pk);
                if b.ok, previous = b.rms_accel; end
            end
            assert(all(abs(y.force_applied)<=pk.force_max));
            rows(end+1,:) = {seed,char(key),pk.ms,rho,previous, ...
                max(abs(y.force_requested)),m}; %#ok<AGROW>
        end
    end
end
T = [cell2table(rows(:,1:6),'VariableNames',{'Seed','Road','Mass_kg', ...
    'LocalRadius','OldRMS','PeakRequest_N'}),struct2table(vertcat(rows{:,7}))];
main = T.Seed==p.road.seed_eval;
disp(T(main,{'Road','Mass_kg','OldRMS','rms_accel','max_travel','min_total_load','ok'}))
fprintf('Invalid cases including extra seeds: %d of %d\n',nnz(~T.ok),height(T));
assert(all(T.ok(main)), 'Reference envelope violation');
comparable = main & isfinite(T.OldRMS);
if any(T.rms_accel(comparable)>=T.OldRMS(comparable))
    warning('comfort:RMS','Inspect reference cases without an RMS improvement.');
end
if any(~T.ok)
    warning('comfort:InvalidCases','Envelope violations found. Inspect T(~T.ok,:).');
end
end
