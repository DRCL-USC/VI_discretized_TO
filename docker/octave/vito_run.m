function vito_res = vito_run(exampleDir, method, outDir)
% Run one upstream example (trajectory optimisation part) in GNU Octave.
%   exampleDir : upstream example folder, e.g. /opt/vito/2_DoublePendulum
%   method     : 'VI' or 'Euler' ('' keeps the script's default)
%   outDir     : folder for generated dynamics, converted script and results
% Returns a struct with the solver status and, for the contact-free examples
% (ncf == 0), the open-loop replay error of the optimised torques.
% (The output is not called 'res': the upstream scripts use res for the
% time-step resolution.)
    root = getenv('VITO_ROOT');
    [~, exName] = fileparts(exampleDir);
    mains = dir(fullfile(exampleDir, 'Main_*.m'));
    mainFile = fullfile(exampleDir, mains(1).name);

    tag = exName;
    if ~isempty(method)
        tag = [exName '_' method];
    end
    dynDir = fullfile(outDir, [exName '_dynamics']);
    preDir = fullfile(root, 'generated', [exName '_dynamics']);
    if ~exist(dynDir, 'dir') && exist(preDir, 'dir')
        copyfile(preDir, dynDir);   % generated at image build time
    end
    setenv('VITO_DYN', dynDir);
    script = fullfile(outDir, [tag '_main.m']);
    [st, msg] = system(sprintf('python3 -I "%s" "%s" "%s"', ...
        fullfile(root, 'docker', 'prepare_main.py'), mainFile, script));
    if st ~= 0
        error('prepare_main.py failed: %s', msg);
    end

    addpath(fullfile(root, 'Utilities', 'Functions'));
    addpath(fullfile(root, 'docker', 'octave'));   % shadows genDynamics.m
    addpath(exampleDir);

    VITO_METHOD = method; %#ok<NASGU> read by the converted script
    tStart = tic;
    solveOk = true;
    try
        source(script);
    catch err
        solveOk = false;
        fprintf('[demo] %s: solver error: %s\n', tag, err.message);
        for kk = 1:numel(err.stack)
            fprintf('[demo]   at %s line %d\n', err.stack(kk).name, err.stack(kk).line);
        end
    end
    vito_res.tag = tag;
    if ~exist('opti', 'var') || ~exist('X', 'var')
        error('%s: the script stopped before the optimisation problem was built', tag);
    end
    vito_res.method = INTEGRATION_METHOD;
    vito_res.seconds = toc(tStart);
    stats = opti.stats();
    vito_res.status = stats.return_status;
    vito_res.success = solveOk && stats.success;
    vito_res.iterations = stats.iter_count;
    pos = opti.debug.value(q);
    control = opti.debug.value(tau_joint);
    vito_res.objective = opti.debug.value(J);
    vito_res.final_q = pos(:, end);
    vito_res.N = N;
    vito_res.dt = dt;

    dlmwrite(fullfile(outDir, [tag '_q.csv']), [(0:N-1)'*dt, pos.'], 'precision', 10);
    dlmwrite(fullfile(outDir, [tag '_tau.csv']), [(0:N-1)'*dt, control.'], 'precision', 10);

    fprintf('[demo] %s: method=%s status=%s iterations=%d objective=%.6g time=%.1fs\n', ...
        tag, vito_res.method, vito_res.status, vito_res.iterations, vito_res.objective, vito_res.seconds);
    fprintf('[demo] %s: final q = [%s]\n', tag, sprintf(' %.4f', vito_res.final_q));

    if nx > 3
        % floating-base examples: body x, height, pitch are q(1:3)
        d = pos(1:3, end) - pos(1:3, 1);
        fprintf('[demo] %s: body displacement dx=%.3f m, dz=%.3f m, rotation=%.3f turns\n', ...
            tag, d(1), d(2), d(3) / (2*pi));
    end
    vito_res.replay_err_lin = NaN;
    vito_res.replay_err_zoh = NaN;
    if ncf == 0
        % Open-loop replay of the optimised torques on the continuous
        % dynamics M(q) ddq = -C(q,dq) - Kd dq + B tau (ode45, tight tolerances)
        if exist('Kd_j', 'var')
            Kdm = Kd_j;
        else
            Kdm = Kd * eye(nx);
        end
        B = eye(nx)(:, 1:nu);
        x0 = [option.qi(:); option.dqi(:)];
        tGrid = (0:N-1) * dt;
        [vito_res.replay_err_lin, vito_res.replay_final_lin] = replay(tGrid, control, 'linear', x0, pos, nx, B, Kdm);
        [vito_res.replay_err_zoh, vito_res.replay_final_zoh] = replay(tGrid, control, 'previous', x0, pos, nx, B, Kdm);
        fprintf('[demo] %s: open-loop replay max|q_sim - q_TO| = %.3e rad (torque linear interp), %.3e (zero-order hold)\n', ...
            tag, vito_res.replay_err_lin, vito_res.replay_err_zoh);
        fprintf('[demo] %s: open-loop replay final|q_sim - q_TO| = %.3e (linear), %.3e (ZOH)\n', ...
            tag, vito_res.replay_final_lin, vito_res.replay_final_zoh);
    end
    % leave the path clean for the next example (same function names)
    rmpath(dynDir);
    rmpath(exampleDir);
end

function [errMax, errFinal] = replay(tGrid, control, interp, x0, pos, nx, B, Kdm)
    tauFun = @(t) interp1(tGrid', control.', min(t, tGrid(end)), interp).';
    f = @(t, x) [x(nx+1:end); ...
                 M(x(1:nx)) \ (-C(x) - Kdm*x(nx+1:end) + B*tauFun(t))];
    opts = odeset('RelTol', 1e-10, 'AbsTol', 1e-10);
    [~, X] = ode45(f, tGrid, x0, opts);
    qSim = X(:, 1:nx).';
    err = abs(qSim - pos);
    errMax = max(err(:));
    errFinal = max(err(:, end));
end
