function outStruct = genDynamics(nx, robotStruct)
% GNU Octave port of Utilities/Functions/genDynamics.m (octave-symbolic / SymPy).
%
% Same mathematics as the upstream MATLAB function (kinematics from the node
% tree, Lagrangian, Euler M/C functions, variational-integrator momenta p0/p1,
% contact Jacobian Jf and the VI terminal joint condition), with these
% Octave-specific changes:
%   * char/cell strings instead of MATLAB string objects,
%   * functions are written by vito_write_function (matlabFunction with
%     vector inputs is not available in octave-symbolic),
%   * output goes to the folder in the VITO_DYN environment variable,
%   * VI_JointTermCon (solve() for the body rates + subs() upstream) is
%     written in its closed form Mjb*(Mbb\pBody) on top of the generated M,
%   * simplify() can be switched off with VITO_SIMPLIFY=0 (expression size
%     only; the functions are mathematically identical).

    outDir = getenv('VITO_DYN');
    if isempty(outDir)
        outDir = fullfile(pwd, 'dynamicsFunctions');
    end
    if ~exist(outDir, 'dir')
        mkdir(outDir);
    end
    marker = fullfile(outDir, 'generated.txt');
    if exist(marker, 'file')
        % same role as the upstream currentRobotStruct.mat check: the folder
        % is per example, so functions generated earlier are reused
        fprintf("Previously generated dynamics functions found in %s - Using previous dynamics\n", outDir);
        addpath(outDir);
        outStruct = 1;
        return
    end
    doSimplify = ~strcmp(getenv('VITO_SIMPLIFY'), '0');
    if doSimplify
        simp = @(e) simplify(e);
    else
        simp = @(e) e;
    end

    tic
    q = sym('q', [nx 1]);
    dq = sym('dq', [nx 1]);
    for ii = 1:nx
        q(ii) = sym(sprintf('q%d', ii), 'real');
        dq(ii) = sym(sprintf('dq%d', ii), 'real');
    end
    % getStruct() builds its joint angles from sym('q',[nx 1]); map those
    % symbols onto the real-valued q1..qn used here
    qUser = sym('q', [nx 1]);

%% Physical Constants
    g = [0; 0; 9.81];

%% Generate Robot Structure from Node Description
    fprintf("Generating Robot Structure...")
    names = fieldnames(robotStruct);

    for ii = 1:length(names)
        activeNode = robotStruct.(names{ii});
        if ~isfield(activeNode, "axis")
            activeNode.axis = [0;1;0];
            activeNode.angle = 0;
        end
        ang = activeNode.angle;
        if isa(ang, 'sym')
            ang = subs(ang, qUser, q);
        end
        loc = activeNode.location;
        if isa(loc, 'sym')
            loc = subs(loc, qUser, q);
        end
        robotStruct.(names{ii}).H = homogTr(ang, activeNode.axis, loc);
        nodeTree = {};
        while ~isempty(activeNode.parent)
            nodeTree = [{char(activeNode.parent)}, nodeTree];
            activeNode = robotStruct.(char(activeNode.parent));
        end
        robotStruct.(names{ii}).tree = nodeTree;
    end
    fprintf("Done!\n")

%% Kinematics
    fprintf("Calculating Robot Kinematics...")
    for ii = 1:length(names)
        activeTree = robotStruct.(names{ii}).tree;
        Htot = sym(eye(4));
        for jj = 1:length(activeTree)
            Htot = Htot*robotStruct.(activeTree{jj}).H;
        end
        Htot = Htot*robotStruct.(names{ii}).H;
        pos = Htot(1:3,4);
        robotStruct.(names{ii}).pos = pos;
        robotStruct.(names{ii}).vel = jacobian(pos, q)*dq;
        robotStruct.(names{ii}).R = Htot(1:3,1:3);
    end

    fprintf("Writing to function...")
    for ii = 1:length(names)
        if ~isfield(robotStruct.(names{ii}), "output")
            robotStruct.(names{ii}).output = 0;
        end
        if robotStruct.(names{ii}).output
            vito_write_function(robotStruct.(names{ii}).pos, ['p' names{ii}], {q}, outDir);
        end
    end
    fprintf("Done!\n")

%% Contact Jacobian
    fprintf("Calculating Feet Jacobian...")
    qFeet = sym([]);
    for ii = 1:length(names)
        if strcmp(robotStruct.(names{ii}).type, "Contact")
            qFeet = [qFeet; robotStruct.(names{ii}).pos];
        end
    end
    if isempty(qFeet)
        Jf = sym(zeros(0, nx));
    else
        Jf = simp(jacobian(qFeet, q));
    end
    fprintf("Writing to function...")
    vito_write_function(Jf, 'Jf', {q}, outDir);
    fprintf("Done!\n")

%% Energy and Lagrangian
    fprintf("Calculating Energies and Lagrangian...")
    KE = sym(0);
    PE = sym(0);
    for ii = 1:length(names)
        if strcmp(robotStruct.(names{ii}).type, "Mass")
            m = robotStruct.(names{ii}).mass;
            I = inertiaMat(robotStruct.(names{ii}).MoI, robotStruct.(names{ii}).PoI);
            PE = PE + m* g.'*robotStruct.(names{ii}).pos;
            KE = KE + (1/2)*m*sum((robotStruct.(names{ii}).vel).^2);
            R = robotStruct.(names{ii}).R;
            Rdot = sym(zeros(3));
            for jj = 1:nx
                Rdot = Rdot + diff(R, q(jj))*dq(jj);
            end
            w_skew = simp(R.'*Rdot);
            w = skewSymToVec(w_skew);
            KE = KE + (1/2)*(w.'*I*w);
        end
    end
    L = simp(KE - PE);
    fprintf("Done!\n")

%% Euler Method Functions
    fprintf("Calculating Mass Matrix...")
    f_qdq = jacobian(L, dq).';
    M = simp(jacobian(f_qdq, dq));
    fprintf("Writing to function...")
    vito_write_function(M, 'M', {q}, outDir);
    fprintf("Done!\n")

    fprintf("Calculating C Vector...")
    CMat = simp(jacobian(f_qdq, q)*dq - jacobian(KE, q).' + jacobian(PE, q).');
    fprintf("Writing to function...")
    vito_write_function(CMat, 'C', {[q;dq]}, outDir);
    fprintf("Done!\n")

%% VI Momenta
    fprintf("Calculating Variational Integrator Momenta...")
    dt = sym('dt', 'real');
    p0 = simp((-dt/2)*jacobian(L, q).' + jacobian(L, dq).');
    p1 = simp((dt/2)*jacobian(L, q).' + jacobian(L, dq).');
    fprintf("Writing to function...")
    vito_write_function(p0, 'p0', {[q;dq], dt}, outDir);
    vito_write_function(p1, 'p1', {[q;dq], dt}, outDir);
    fprintf("Done!\n")

%% Auxilliary Functions
    fprintf("Calculating Auxilliary Functions...")
    if nx > 3
        % Joint momenta when the joint rates are zero and the body momenta are
        % pBody. The momenta are M(q)*dq (L = 1/2 dq'M dq - PE), so with
        % dq(4:end) = 0: dq(1:3) = Mbb \ pBody and p_joint = Mjb * dq(1:3).
        % This is the closed form of the upstream solve()/subs() result; it
        % is written as a function of the generated M to avoid inverting a
        % large symbolic 3x3 block. Same argument list as upstream:
        % [q; pBody; dq(4:end)]; the joint rates are unused (upstream too) and
        % the scripts pass only [q; pBody].
        fprintf("Writing to function...")
        fid = fopen(fullfile(outDir, 'VI_JointTermCon.m'), 'w');
        fprintf(fid, 'function out = VI_JointTermCon(in1)\n');
        fprintf(fid, '%% Generated by docker/octave/genDynamics.m\n');
        % MX input: trace once on SX so that the 3x3 solve is symbolic (an MX
        % linear solve cannot be expanded to SX by Opti with expand=true)
        fprintf(fid, 'persistent F\n');
        fprintf(fid, 'if isa(in1, ''casadi.MX'')\n');
        fprintf(fid, '    if isempty(F)\n');
        fprintf(fid, '        s = casadi.SX.sym(''in1'', %d);\n', nx+3);
        fprintf(fid, '        F = casadi.Function(''VI_JointTermCon'', {s}, {VI_JointTermCon_expr(s)});\n');
        fprintf(fid, '    end\n');
        fprintf(fid, '    out = F(in1);\n');
        fprintf(fid, 'else\n');
        fprintf(fid, '    out = VI_JointTermCon_expr(in1);\n');
        fprintf(fid, 'end\n');
        fprintf(fid, 'end\n\n');
        fprintf(fid, 'function out = VI_JointTermCon_expr(in1)\n');
        fprintf(fid, 'q = in1(1:%d);\n', nx);
        fprintf(fid, 'pBody = in1(%d:%d);\n', nx+1, nx+3);
        fprintf(fid, 'Mq = M(q);\n');
        fprintf(fid, 'out = Mq(4:%d, 1:3) * (Mq(1:3, 1:3) \\ pBody);\n', nx);
        fprintf(fid, 'end\n');
        fclose(fid);
    end
    fprintf("Done!\n")

    fid = fopen(marker, 'w');
    fprintf(fid, 'nx = %d\n', nx);
    fclose(fid);
    addpath(outDir);
    outStruct = robotStruct;
    toc
end

function H = homogTr(ang, axis, trans)
    if size(trans,2) > size(trans,1)
        trans = trans';
    end
    H = [rotFromAxis(ang,axis), sym(trans);
        sym([0 0 0 1])];
end

function rotm = rotFromAxis(ang, axis)
    if size(axis,2) > size(axis,1)
        axis = axis';
    end
    normAxis = axis/norm(axis);
    ang = sym(ang);
    rotm = cos(ang)*eye(3) + sin(ang)*skewSym(normAxis) + (1-cos(ang))*(normAxis)*normAxis';
end

function skewMat = skewSym(vec)
    skewMat = [0 -vec(3) vec(2);
               vec(3) 0 -vec(1);
               -vec(2) vec(1) 0;];
end

function vec = skewSymToVec(s)
    if ~all(isAlways(s + s.' == 0))
        error("Matrix is not skew symmetric! Check inputs")
    else
        vec = [s(2,1);s(1,3);s(3,2)];
    end
end
