function vito_gen(exampleDir, outDir)
% Pre-generate the symbolic dynamics of one example (used at image build
% time for the slow 7-DOF quadruped so that the demo only runs the TO).
    pkg load symbolic
    warning('off', 'all');
    root = getenv('VITO_ROOT');
    addpath(fullfile(root, 'Utilities', 'Functions'));
    addpath(fullfile(root, 'docker', 'octave'));
    addpath(exampleDir);
    [~, exName] = fileparts(exampleDir);
    g = dir(fullfile(exampleDir, 'get*Struct*.m'));
    [~, getter] = fileparts(g(1).name);
    setenv('VITO_DYN', fullfile(outDir, [exName '_dynamics']));
    [nx, robotStruct] = feval(getter);
    genDynamics(nx, robotStruct);
end
