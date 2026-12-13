function ok = vito_demo(examples, outDir)
% Headless demo: run the upstream examples with Octave + CasADi/IPOPT.
% Contact-free examples are solved with both Euler and VI discretisation and
% the optimised torques are replayed open loop on the continuous dynamics
% (the paper's accuracy argument: the VI trajectory is dynamically
% consistent, the Euler one drifts). Examples with contact are solved with
% the script's default method (VI).
    pkg load symbolic
    warning('off', 'all');
    addpath(getenv('CASADI_DIR'));
    ok = true;
    results = {};
    for k = 1:numel(examples)
        ex = examples{k};
        exDir = fullfile(getenv('VITO_ROOT'), ex);
        fprintf('\n[demo] ===== %s =====\n', ex);
        if any(strcmp(ex, {'1_SinglePendulum', '2_DoublePendulum', '3_CartPole', '3_5_CartPendulum'}))
            rE = vito_run(exDir, 'Euler', outDir);
            rV = vito_run(exDir, 'VI', outDir);
            % each method is credited with its better torque interpolation
            % (zero-order hold or linear)
            eE = min(rE.replay_err_lin, rE.replay_err_zoh);
            eV = min(rV.replay_err_lin, rV.replay_err_zoh);
            pass = rE.success && rV.success && eV < eE;
            fprintf('[demo] %s: best replay error Euler %.3e vs VI %.3e -> VI %.1fx more accurate: %s\n', ...
                ex, eE, eV, eE / eV, ifelse_str(pass, 'OK', 'FAIL'));
            results{end+1} = rE; %#ok<AGROW>
            results{end+1} = rV; %#ok<AGROW>
        else
            r = vito_run(exDir, '', outDir);
            pass = r.success;
            fprintf('[demo] %s: %s\n', ex, ifelse_str(pass, 'OK', 'FAIL'));
            results{end+1} = r; %#ok<AGROW>
        end
        ok = ok && pass;
    end
    fprintf('\n[demo] ===== summary =====\n');
    for k = 1:numel(results)
        r = results{k};
        fprintf('[demo] %-24s %-6s %-22s iter=%4d  obj=%-12.6g  replay_err(lin/zoh)=%.3e/%.3e  %.1fs\n', ...
            r.tag, r.method, r.status, r.iterations, r.objective, r.replay_err_lin, r.replay_err_zoh, r.seconds);
    end
    fprintf('[demo] outputs in %s\n', outDir);
end

function s = ifelse_str(c, a, b)
    if c
        s = a;
    else
        s = b;
    end
end
