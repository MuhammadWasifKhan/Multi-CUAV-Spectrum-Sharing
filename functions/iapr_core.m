function varargout=iapr_core(action,cfg,scene,varargin)
% Shared EXACT seven-block IAPR communication + trajectory optimizer.
% Derived from user-reviewed IAPR four-case same-UAV opposite-band solver.
% Block 6 selects case-driven raw-KKT same-band power reuse directions jointly
% with protection and opposite-band compensation.
% Actions: 'trajectory', 'slot', 'checktraj'.
% All results originate from the explicit channel/SINR, Hungarian,
% unprotected MRT, KKT, case evaluation, constrained power SCA-CVX and
% trajectory SCA-CVX routines below.
if strcmpi(action,'test_pair_reuse')
    assert(exist('cvx_begin','file')==2,'CVX 2.2 required.');
    iapr_test_pair_reuse();
    if nargout,varargout={true};end
    return;
end
global IAPR_COMPENSATION_WEIGHT IAPR_POWER_SCA_ITERS IAPR_CSI_PSI;
IAPR_COMPENSATION_WEIGHT=cfg.IAPR_COMPENSATION_WEIGHT;
IAPR_POWER_SCA_ITERS=cfg.IAPR_POWER_SCA_ITERS;
IAPR_CSI_PSI=cfg.csi_psi;
if ~strcmp(action,'checktraj')
    assert(exist('cvx_begin','file')==2,'CVX 2.2 required.');
end
qStart=iapr_start_points(cfg.U);
qEnd=qStart;
Ppbs=cfg.P_PBS*ones(size(scene.WP,1),1);
Pwifi=cfg.P_WIFI*ones(size(scene.WW,1),1);
GL=10^((cfg.GammaLic_dBm-30)/10)*ones(size(scene.WP,1),1);
GU=10^((cfg.GammaUn_dBm-30)/10)*ones(size(scene.WW,1),1);
N0L=10^((cfg.N0_dBmHz+10*log10(cfg.Bsc_lic)-30)/10);
N0U=10^((cfg.N0_dBmHz+10*log10(cfg.Bsc_un)-30)/10);
stepMax=cfg.Vmax_UAV*cfg.dt_fixed;
args={scene.WS,scene.WP,scene.WW,cfg.w_b,cfg.w_wifi,cfg.H,...
    cfg.f_lic,cfg.f_un,cfg.f_lic,cfg.f_un,cfg.c,cfg.A2G,...
    cfg.n_pbs,cfg.n_wifi,scene.Shadow,Ppbs,Pwifi,N0L,N0U,GL,GU,...
    cfg.Pmax_lic,cfg.Pmax_un,cfg.QoS_target,cfg.Bsc_lic,cfg.Bsc_un};
switch lower(action)
    case 'trajectory'
        N=varargin{1}; drop=varargin{2};
        hover=make_multi_hover_points_closed(qStart,scene.WS,cfg.area);
        Q0=build_multi_fly_hover_trajectory(qStart,hover,qEnd,N,stepMax,cfg.area);
        if ~check_multi_traj_feasibility(Q0,qStart,qEnd,stepMax,cfg.area,cfg.Dmin_UAV)
            Q0=repair_multi_trajectory_cvx(Q0,cfg.area,stepMax,qStart,qEnd,cfg.Dmin_UAV);
        end
        assert(check_multi_traj_feasibility(Q0,qStart,qEnd,stepMax,cfg.area,cfg.Dmin_UAV),...
            'Initial UAV trajectory infeasible.');
        [Q,traceHz]=build_multi_traj_AO_qos_bf(Q0,qStart,qEnd,args{:},...
            cfg.AO_AP_iter,cfg.AO_traj_iter,stepMax,cfg.alpha_traj,...
            cfg.fd_eps,cfg.area,cfg.Nsamp_traj,cfg.Dmin_UAV,...
            cfg.trajSeedBase+10000*drop+10,cfg.useRayleigh,...
            cfg.useShadow,cfg.useShadowA2G,cfg.Nt,cfg.MM_iter,...
            cfg.MM_leakFrac,cfg.MM_reg_alpha,'prop-pb-mrt','Final IAPR');
        assert(check_multi_traj_feasibility(Q,qStart,qEnd,stepMax,cfg.area,cfg.Dmin_UAV),...
            'Final trajectory violates motion/separation constraints.');
        varargout={Q,traceHz,Q0};
    case 'slot'
        Qslot=varargin{1}; seedNow=varargin{2};
        [estRate,estLeakL,estLeakU,tx,~,diag]=eval_slot_multi_qos_bf(...
            Qslot,args{:},cfg.AO_AP_iter,seedNow,cfg.useRayleigh,...
            cfg.useShadow,cfg.useShadowA2G,cfg.Nt,cfg.MM_iter,...
            cfg.MM_leakFrac,cfg.MM_reg_alpha,'prop-pb-mrt',0,false);
        trueRate=estRate;trueLeakL=estLeakL;trueLeakU=estLeakU;
        if cfg.csi_psi>0
            % Actual SINR/leakage is computed with true realized channels,
            % not the noisy estimates used by the optimization blocks.
            IAPR_CSI_PSI=0;
            [HLtrue,HUtrue,HPtrue,HWtrue,hp2,hw2]=gen_multi_channels_vec(...
                Qslot,scene.WS,scene.WP,scene.WW,cfg.w_b,cfg.w_wifi,cfg.H,...
                cfg.f_lic,cfg.f_un,cfg.f_lic,cfg.f_un,cfg.c,cfg.A2G,...
                cfg.n_pbs,cfg.n_wifi,scene.Shadow,seedNow,...
                cfg.useRayleigh,cfg.useShadow,cfg.useShadowA2G,cfg.Nt);
            IAPR_CSI_PSI=cfg.csi_psi;
            trueRate=compute_global_sum_rate_band_interuav(tx,HLtrue,hp2,Ppbs,N0L,cfg.Bsc_lic,'lic')+...
                     compute_global_sum_rate_band_interuav(tx,HUtrue,hw2,Pwifi,N0U,cfg.Bsc_un,'un');
            trueLeakL=aggregate_interference_by_channel(tx,HPtrue,GL,'lic');
            trueLeakU=aggregate_interference_by_channel(tx,HWtrue,GU,'un');
        end
        assert(isfinite(trueRate) && trueRate>=0,'Nonfinite IAPR achieved rate.');
        % For perfect CSI, assert true individual PU/WU protection.
        if cfg.csi_psi==0
            assert(all(trueLeakL<=GL*(1+1e-6)) && all(trueLeakU<=GU*(1+1e-6)),...
                'Individual PU/WU interference violation under perfect CSI.');
        end
        violation=any(trueLeakL>GL*(1+1e-6)) || any(trueLeakU>GU*(1+1e-6));
        varargout={trueRate,diag,violation,estRate,tx,trueLeakL,trueLeakU};
    case 'checktraj'
        Q=varargin{1};
        varargout={check_multi_traj_feasibility(Q,qStart,qEnd,stepMax,cfg.area,cfg.Dmin_UAV)};
    otherwise
        error('Unknown iapr_core action: %s',action);
end
end

function q=iapr_start_points(U)
% Keep the user's EXACT 3-C-UAV initial coordinates. Additional UAVs use
% fixed, distinct, collision-free coordinates only in the UAV-count sweep.
master=[120 850;260 180;430 620;850 850;820 200;600 380;150 450;550 930];
assert(U>=1 && U<=size(master,1),'Supported U: 1..8.');
q=master(1:U,:);
for u=1:U-1
    for v=u+1:U
        assert(norm(q(u,:)-q(v,:))>=100,'Initial UAV separation infeasible.');
    end
end
end

function e=iapr_estimate_channel(h,psi)
% Independent, normalized complex channel estimation error.
Nt=numel(h);
sigma=norm(h)/sqrt(max(Nt,1));
e=sqrt(max(0,1-psi^2))*h + psi*sigma*(randn(Nt,1)+1j*randn(Nt,1))/sqrt(2);
end

function same=compare_tx_numeric_stage(a,b,tol)
same=numel(a)==numel(b);
if ~same,return;end
for uu=1:numel(a)
    fields={'users','idxLic','idxUn','pLic','pUn'};
    for ff=1:numel(fields)
        x=a(uu).(fields{ff}); y=b(uu).(fields{ff});
        if ~isequal(size(x),size(y)) || numel(x)~=numel(y)
            same=false;return;
        end
        if isempty(x),continue;end
        if max(abs(double(x(:))-double(y(:))))>tol
            same=false;return;
        end
    end
    for field={'vLic','vUn'}
        x=a(uu).(field{1});y=b(uu).(field{1});
        if numel(x)~=numel(y),same=false;return;end
        for ii=1:numel(x)
            if ~isequal(size(x{ii}),size(y{ii})) || ...
                    max(abs(x{ii}(:)-y{ii}(:)))>tol
                same=false;return;
            end
        end
    end
end
end

function q_hover_all = make_multi_hover_points_closed(q_start_all,WS,area)
% Closed-loop compatible hover/service point selection.
% Each SU is assigned to its nearest UAV initial point. Each UAV then uses
% the centroid of its assigned SUs as the hover/service point.
U = size(q_start_all,1);
K = size(WS,1);
assign = zeros(K,1);
q_hover_all = zeros(U,2);
for k = 1:K
    distToUAV = vecnorm(q_start_all - WS(k,:),2,2);
    [~,uBest] = min(distToUAV);
    assign(k) = uBest;
end
for u = 1:U
    ids = find(assign == u);
    if isempty(ids)
        q_hover_all(u,:) = q_start_all(u,:);
    else
        q_hover_all(u,:) = mean(WS(ids,:),1);
    end
    q_hover_all(u,:) = min(max(q_hover_all(u,:),0),area);
end
end

function Q = build_multi_fly_hover_trajectory(q_start_all,q_hover_all,q_end_all,N,stepMax,area)
% Closed-loop/non-stationary initialization.
% If q_end_all = q_start_all,this creates q0 -> hover/service point -> q0.
% If the hover point is too far for the available N and stepMax,it uses the
% farthest feasible point along the q0-to-hover direction and still returns.
U = size(q_start_all,1);
Q = zeros(U,N,2);
for u = 1:U
    qs = q_start_all(u,:);
    qh = q_hover_all(u,:);
    qe = q_end_all(u,:);
    d1 = norm(qh - qs);
    d2 = norm(qe - qh);
    totalDist = d1 + d2;
    maxDist = stepMax*(N-1);
    % If the selected hover point is infeasible,pull it back along the
    % start-hover direction so that a return path remains feasible.
    if totalDist > maxDist && d1 > 1e-12
        % For closed-loop qs=qe,the feasible hover distance is maxDist/2.
        % For general qs~=qe this scale is a safe conservative fallback.
        scale = min(1,0.95*maxDist/max(totalDist,1e-12));
        qh = qs + scale*(qh - qs);
        qh = min(max(qh,0),area);
        d1 = norm(qh - qs);
        d2 = norm(qe - qh);
    end
    n1 = ceil(d1/max(stepMax,1e-12));
    n2 = ceil(d2/max(stepMax,1e-12));
    totalMove = n1 + n2;
    pts = zeros(N,2);
    idx = 1;
    pts(idx,:) = qs;
    if totalMove <= N-1 && totalMove > 0
        hoverSteps = (N-1) - totalMove;
        for ii = 1:n1
            idx = idx + 1;
            a = ii/max(n1,1);
            pts(idx,:) = (1-a)*qs + a*qh;
        end
        for ii = 1:hoverSteps
            idx = idx + 1;
            pts(idx,:) = qh;
        end
        for ii = 1:n2
            idx = idx + 1;
            a = ii/max(n2,1);
            pts(idx,:) = (1-a)*qh + a*qe;
        end
        if idx < N
            pts(idx+1:N,:) = repmat(qe,N-idx,1);
        end
    else
        % Final fallback: direct path. This only becomes stationary when
        % qs=qe and no feasible hover displacement exists.
        for n = 1:N
            a = (n-1)/(N-1);
            pts(n,:) = (1-a)*qs + a*qe;
        end
    end
    Q(u,:,:) = min(max(pts(1:N,:),0),area);
end
Q = project_multi_trajectory(Q,area,stepMax,q_start_all,q_end_all,30);
% Collision avoidance is checked/repaired by the caller after initialization.
end

function [Qout,rateTraceHz] = build_multi_traj_AO_qos_bf(Qinit,q_start_all,q_end_all,WS,WP,WW,w_b,w_wifi,H,...
        f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
        P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
        Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,...
        AO_traj_iter,stepMax,alpha_traj,fd_eps,area,Nsamp,Dmin_UAV,seedBase,...
        useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,...
        methodMode,displayName)
% OUTER AO WITH TRAJECTORY AS THE FINAL BLOCK.
% ------------------------------------------------------------
% At the current trajectory Q:
%   (1) dual-band normalized HCG association (licensed + unlicensed)
%   (2) licensed + unlicensed subchannel allocation
%   (3) unprotected MRT beamforming on both bands
%   (4) unprotected KKT/water-filling on both bands
%   (5) four-case interference evaluation ONLY (no power change)
%   (6) four-case-guided opposite-band SCA-CVX power reallocation
%       with individual PU/WU protection INSIDE the SCA constraints
% are solved by eval_slot_multi_qos_bf().
%
% Only AFTER those communication variables are obtained do we perform:
%   (7) one JOINT all-UAV/all-waypoint analytical first-order Taylor SCA
%       trajectory update.
%
% During the SCA step the accepted communication variables are frozen while
% differentiating the original Al-Hourani large-scale gain analytically.
% The resulting model is local, so a trust region/backtracking is used.
% A trajectory candidate is accepted ONLY after the complete communication
% problem (including IAPR Step 6) is re-solved at Qtrial and its true sum rate is
% no smaller than the incumbent.  Hence the sequence is:
%
%   resources + IAPR  ->  trajectory SCA  ->  re-solve resources + IAPR
%
% and then repeat until AO_traj_iter or convergence.
% fd_eps is retained only for interface compatibility; no finite differences.
if exist('cvx_begin','file') ~= 2
    error('CVX is required for joint trajectory optimization.');
end
U=size(Qinit,1); N=size(Qinit,2);
if check_multi_traj_feasibility(Qinit,q_start_all,q_end_all,stepMax,area,Dmin_UAV)
    Qout=Qinit;
else
    Qout=repair_multi_trajectory_cvx(Qinit,area,stepMax,q_start_all,q_end_all,Dmin_UAV);
end
fixedEvalSeed=seedBase+700000;
prevRate=evaluate_multi_trajectory_qos_bf(Qout,WS,WP,WW,w_b,w_wifi,H,...
    f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
    P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
    Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,fixedEvalSeed,...
    useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode);
rateTraceHz=nan(AO_traj_iter+1,1);
rateTraceHz(1)=prevRate;
maxBacktracks=3; minRadius=1e-3;
for ao=1:AO_traj_iter
    Qbase=Qout;
    gradRate=zeros(U,N,2);
    baseLeak=zeros(numel(GammaLic)+numel(GammaUn),N);
    gradLeak=zeros(numel(GammaLic)+numel(GammaUn),U,N,2);
    % All slot gradients are assembled BEFORE the single global CVX solve.
    for n=2:N-1
        Qslot=squeeze(Qbase(:,n,:));
        seed=fixedEvalSeed+n; % same realized fading as the acceptance objective
        % Communication solution FIRST at fixed Qslot.  tx returned here is
        % already the feasible, rate-accepted IAPR Step 6 solution.
        [~,~,~,tx] = eval_slot_multi_qos_bf(Qslot,WS,WP,WW,w_b,w_wifi,H,...
            f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
            P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
            Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,...
            seed,useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode);
        [gr,leak,gl]=joint_analytic_slot_derivatives(Qslot,tx,WS,WP,WW,w_b,w_wifi,H,...
            f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
            P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
            seed,useRayleigh,useShadow,useShadowA2G,Nt,Bsc_lic,Bsc_un);
        gradRate(:,n,:)=reshape(gr,[U,1,2]);
        baseLeak(:,n)=leak;
        gradLeak(:,:,n,:)=reshape(gl,[numel(leak),U,1,2]);
    end
    if ~all(isfinite(gradRate(:))) || ~all(isfinite(gradLeak(:)))
        warning('Nonfinite analytical derivatives: retaining previous trajectory.');
        break;
    end
    radius=min(stepMax,max(minRadius,alpha_traj*stepMax));
    accepted=false;
    for bt=1:maxBacktracks
        [Qtrial,solved]=joint_traj_cvx_analytic(Qbase,gradRate,baseLeak,gradLeak,...
            q_start_all,q_end_all,stepMax,area,radius,Dmin_UAV);
        if solved && check_multi_traj_feasibility(Qtrial,q_start_all,q_end_all,stepMax,area,Dmin_UAV)
            % Re-solve ALL communication blocks, including IAPR Step 6, at the
            % candidate trajectory before accepting the SCA waypoint update.
            trialRate=evaluate_multi_trajectory_qos_bf(Qtrial,WS,WP,WW,w_b,w_wifi,H,...
                f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
                P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
                Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,fixedEvalSeed,...
                useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode);
            if isfinite(trialRate) && trialRate>=prevRate-1e-9*max(1,abs(prevRate))
                Qout=Qtrial;
                rateTraceHz(ao+1)=trialRate;
                accepted=true;
                if abs(trialRate-prevRate)<=1e-5*max(1,abs(prevRate))
                    rateTraceHz(ao+1:end)=trialRate;
                    return;
                end
                prevRate=trialRate;
                break;
            end
        end
        radius=radius/2;
        if radius<minRadius, break; end
    end
    if ~accepted
        break;
    end
end
for tt=2:numel(rateTraceHz)
    if ~isfinite(rateTraceHz(tt)),rateTraceHz(tt)=rateTraceHz(tt-1);end
end
end

function [Qtrial,solved]=joint_traj_cvx_analytic(Q0,gradR,L0,gradL,qStart,qEnd,stepMax,area,radius,Dmin_UAV)
% A SINGLE convex program for all 3 UAVs and all N waypoints.
% Linearized normalized aggregate interference is enforced conservatively
% locally; true protected interference is rechecked by slot allocation.
[U,N,~]=size(Q0); S=size(L0,1);
X0=reshape(permute(Q0,[2 3 1]),N,2*U);
G=reshape(permute(gradR,[2 3 1]),N,2*U);
% Scale rate gradient to improve numerical conditioning.
scale=max(1,max(abs(G(:))));
solved=false; Qtrial=Q0;
% An interrupted/failed earlier iteration can leave an unfinished CVX
% problem in this MATLAB function scope. Clear it before opening a new one.
try
    cvx_clear;
catch cleanupME
    warning('Joint trajectory CVX pre-cleanup: %s',cleanupME.message);
end
try
    cvx_begin quiet
        variable X(N,2*U)
        expressions leakageLinear(S,N)
        maximize( sum(sum((G/scale).*(X-X0))) - ...
            (1e-4/max(radius^2,1e-9))*sum_square(reshape(X-X0,N*2*U,1)) )
        subject to
            X(:)>=0; X(:)<=area;
            for u=1:U
                cols=2*u-1:2*u;
                X(1,cols)==qStart(u,:);
                X(N,cols)==qEnd(u,:);
                for n=1:N-1
                    norm(X(n+1,cols)-X(n,cols),2)<=stepMax;
                end
                for n=2:N-1
                    norm(X(n,cols)-X0(n,cols),2)<=radius;
                end
            end
            % Convex inner approximation of pairwise non-collision.
            % At feasible Q0: ||d||^2 >= Dmin^2 is conservatively enforced
            % by ||d0||^2 + 2*d0'*(d-d0) >= Dmin^2.
            % The same check applies to all time slots, including endpoints.
            for n=1:N
                for u=1:U-1
                    for v=u+1:U
                        cu=2*u-1:2*u; cv=2*v-1:2*v;
                        d0=X0(n,cu)-X0(n,cv);
                        if sum(d0.^2)<Dmin_UAV^2-1e-5
                            error('Joint SCA requires a collision-free expansion path.');
                        end
                        2*d0*(X(n,cu)-X(n,cv)).' - sum(d0.^2) >= Dmin_UAV^2;
                    end
                end
            end
            for n=2:N-1
                for s=1:S
                    % A small numerical margin keeps baseline feasible.
                    leakageLinear(s,n)=L0(s,n);
                    for u=1:U
                        leakageLinear(s,n)=leakageLinear(s,n)+...
                            squeeze(gradL(s,u,n,:)).'*(X(n,2*u-1:2*u)-X0(n,2*u-1:2*u)).';
                    end
                    leakageLinear(s,n)<=1+1e-6;
                end
            end
    cvx_end
    solved=contains(lower(cvx_status),'solved') && all(isfinite(X(:)));
    if solved
        Qtrial=permute(reshape(X,N,2,U),[3 1 2]);
    end
catch ME
    warning('Joint trajectory CVX: %s',ME.message);
    try,cvx_clear;catch,end
end
end

function [gradRate,L0,gradLeak]=joint_analytic_slot_derivatives(Q,tx,WS,WP,WW,w_b,w_wifi,H,...
    fL,fU,fP,fW,c,A2G,nP,nW,Shadow,Ppbs,Pwifi,sigmaL,sigmaU,GammaL,GammaU,...
    seed,useRayleigh,useShadow,useShadowA2G,Nt,BscL,BscU)
% Exact derivative of frozen-resource, fixed-fading SINR w.r.t. positions.
% h(q)=h(q0)*sqrt(g(q)/g(q0)) under common small-scale fading.
[HL,HU,HP,HW,hp2,hw2]=gen_multi_channels_vec(Q,WS,WP,WW,w_b,w_wifi,H,...
    fL,fU,fP,fW,c,A2G,nP,nW,Shadow,seed,useRayleigh,useShadow,useShadowA2G,Nt);
U=size(Q,1); S=numel(GammaL)+numel(GammaU);
gradRate=zeros(U,2); L0=zeros(S,1); gradLeak=zeros(S,U,2);
for band=1:2
    if band==1
        HS=HL; HT=HP; W=WP; f=fL; hI=hp2; PI=Ppbs; noise=sigmaL;
        gamma=GammaL; offset=0; bw='lic'; Bsc=BscL;
    else
        HS=HU; HT=HW; W=WW; f=fU; hI=hw2; PI=Pwifi; noise=sigmaU;
        gamma=GammaU; offset=numel(GammaL); bw='un'; Bsc=BscU;
    end
    K=size(WS,1); gainGrad=zeros(U,K,2);
    for u=1:U
        for k=1:K
            [~,dg]=a2g_gain_and_gradient(Q(u,:),WS(k,:),H,f,c,A2G,...
                useShadowA2G,Shadow.a2g_su_z(k));
            gainGrad(u,k,:)=dg;
        end
        [idx,p,vList]=get_band_fields(tx,u,bw);
        for ell=1:size(idx,1)
            sc=idx(ell,2);
            if sc<1 || sc>numel(gamma),continue;end
            [~,dg]=a2g_gain_and_gradient(Q(u,:),W(sc,:),H,f,c,A2G,...
                useShadowA2G,ternary_shadow_z(Shadow,sc,band));
            term=p(ell)*abs(HT{u,sc}'*vList{ell})^2;
            L0(offset+sc)=L0(offset+sc)+term/max(gamma(sc),realmin);
            gradLeak(offset+sc,u,:)=reshape(squeeze(gradLeak(offset+sc,u,:)).' +...
                term/max(gamma(sc),realmin)*dg,[1,1,2]);
        end
    end
    for u=1:U
        [idx,p,vList]=get_band_fields(tx,u,bw);
        for ell=1:size(idx,1)
            k=tx(u).users(idx(ell,1)); sc=idx(ell,2);
            if sc<1 || sc>numel(PI),continue;end
            sig=p(ell)*abs(HS{u,k}'*vList{ell})^2;
            den=noise+hI(k)*PI(sc);
            denGrad=zeros(U,2);
            for v=1:U
                if v==u,continue;end
                [idxV,pV,vV]=get_band_fields(tx,v,bw);
                for ee=1:size(idxV,1)
                    if idxV(ee,2)==sc
                        inter=pV(ee)*abs(HS{v,k}'*vV{ee})^2;
                        den=den+inter;
                        denGrad(v,:)=denGrad(v,:)+inter*squeeze(gainGrad(v,k,:)).';
                    end
                end
            end
            den=max(den,1e-30);
            coeff=1/(log(2)*(den+sig));
            gradRate(u,:)=gradRate(u,:)+sig*coeff*squeeze(gainGrad(u,k,:)).'*Bsc;
            for v=1:U
                if v~=u
                    gradRate(v,:)=gradRate(v,:)-sig/den*coeff*denGrad(v,:)*Bsc;
                end
            end
        end
    end
end
end

function z=ternary_shadow_z(Shadow,sc,band)
if band==1,z=Shadow.a2g_pu_z(sc);else,z=Shadow.a2g_wu_z(sc);end
end

function [g,gradLog]=a2g_gain_and_gradient(q,w,H,f,c,A,useShadow,z)
% gradLog = gradient of log(g), not gradient of g.
d=q-w; r2=sum(d.^2); r=sqrt(r2); D=r2+H^2;
theta=atan2d(H,max(r,1e-9));
p=1/(1+A.a*exp(-A.b*(theta-A.a)));
if r<1e-9
    gradTheta=[0,0];
else
    gradTheta=-(180/pi)*H/D*d/r;
end
gradP=A.b*p*(1-p)*gradTheta;
eta=p*A.etaLoS_dB+(1-p)*A.etaNLoS_dB;
gradEta=(A.etaLoS_dB-A.etaNLoS_dB)*gradP;
if useShadow
    variance=p*A.sigmaLoS_dB^2+(1-p)*A.sigmaNLoS_dB^2;
    sd=sqrt(max(variance,1e-30));
    sh=sd*z;
    gradSh=z*(A.sigmaLoS_dB^2-A.sigmaNLoS_dB^2)/(2*sd)*gradP;
else
    sh=0; gradSh=[0,0];
end
pl=20*log10(4*pi*f*sqrt(D)/c)+eta+sh;
g=10^(-pl/10);
gradLog=-d/D-(log(10)/10)*(gradEta+gradSh);
% FSPL is 20log10(distance), so its log-gain derivative is -2*d/D.
gradLog=gradLog-d/D;
end

function Qfixed=repair_multi_trajectory_cvx(Qraw,area,stepMax,qStart,qEnd,Dmin_UAV)
% Joint convex projection with a safe collision-free straight-line anchor.
% Collision halfspaces linearized at the anchor are an INNER approximation;
% the safe anchor is a fallback, never an unchecked per-UAV projection.
U=size(Qraw,1); N=size(Qraw,2);
anchor=zeros(U,N,2);
for u=1:U
    if norm(qEnd(u,:)-qStart(u,:))>(N-1)*stepMax+1e-8
        error('UAV %d: endpoints unreachable.',u);
    end
    for n=1:N
        t=(n-1)/(N-1);
        anchor(u,n,:)=(1-t)*qStart(u,:)+t*qEnd(u,:);
    end
end
if ~check_multi_traj_feasibility(anchor,qStart,qEnd,stepMax,area,Dmin_UAV)
    error(['Straight-line collision-free anchor unavailable. Supply a ' ...
           'collision-free initial trajectory for this geometry.']);
end
if check_multi_traj_feasibility(Qraw,qStart,qEnd,stepMax,area,Dmin_UAV)
    Qfixed=Qraw; return;
end
Xraw=reshape(permute(Qraw,[2 3 1]),N,2*U);
X0=reshape(permute(anchor,[2 3 1]),N,2*U);
Qfixed=anchor;
% Clear any unfinished model from an earlier repair attempt.
try
    cvx_clear;
catch cleanupME
    warning('Trajectory repair CVX pre-cleanup: %s',cleanupME.message);
end
try
    cvx_begin quiet
        variable X(N,2*U)
        minimize(sum_square(reshape(X-Xraw,N*2*U,1)))
        subject to
            X(:)>=0; X(:)<=area;
            for u=1:U
                cols=2*u-1:2*u;
                X(1,cols)==qStart(u,:);
                X(N,cols)==qEnd(u,:);
                for n=1:N-1
                    norm(X(n+1,cols)-X(n,cols),2)<=stepMax;
                end
            end
            for n=1:N
                for u=1:U-1
                    for v=u+1:U
                        cu=2*u-1:2*u; cv=2*v-1:2*v;
                        d0=X0(n,cu)-X0(n,cv);
                        2*d0*(X(n,cu)-X(n,cv)).'-sum(d0.^2)>=Dmin_UAV^2;
                    end
                end
            end
    cvx_end
    if contains(lower(cvx_status),'solved') && all(isfinite(X(:)))
        candidate=permute(reshape(X,N,2,U),[3 1 2]);
        if check_multi_traj_feasibility(candidate,qStart,qEnd,stepMax,area,Dmin_UAV)
            Qfixed=candidate;
        else
            warning('Joint collision-safe repair failed feasibility check; using safe anchor.');
        end
    else
        warning('Joint collision-safe repair status %s; using safe anchor.',cvx_status);
    end
catch ME
    warning('Joint collision-safe repair: %s; using safe anchor.',ME.message);
    try,cvx_clear;catch,end
end
assert(check_multi_traj_feasibility(Qfixed,qStart,qEnd,stepMax,area,Dmin_UAV), ...
    'Unable to construct a collision-free feasible path.');
end

function ok=check_multi_traj_feasibility(Q,qStart,qEnd,stepMax,area,Dmin_UAV)
ok=true;
for u=1:size(Q,1)
    X=squeeze(Q(u,:,:));
    ok=ok && norm(X(1,:)-qStart(u,:))<1e-5 && ...
        norm(X(end,:)-qEnd(u,:))<1e-5 && ...
        all(X(:)>=-1e-5) && all(X(:)<=area+1e-5) && ...
        all(sqrt(sum(diff(X,1,1).^2,2))<=stepMax+1e-5);
end
if nargin>=6 && Dmin_UAV>0
    for n=1:size(Q,2)
        for u=1:size(Q,1)-1
            for v=u+1:size(Q,1)
                duv=squeeze(Q(u,n,:)-Q(v,n,:));
                ok=ok && norm(duv,2)>=Dmin_UAV-1e-5;
            end
        end
    end
end
end

function avgRate = evaluate_multi_trajectory_qos_bf(Q,WS,WP,WW,w_b,w_wifi,H,...
        f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
        P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
        Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,seedBase,...
        useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode)
N = size(Q,2);
sumRate = 0;
for n = 1:N
    sumRate = sumRate + eval_slot_multi_qos_bf(...
        squeeze(Q(:,n,:)),WS,WP,WW,w_b,w_wifi,H,f_lic,f_un,f_pbs,f_wifi,c,...
        A2G,n_pbs,n_wifi,Shadow,P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,...
        GammaLic,GammaUn,Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,...
        seedBase+n,useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode);
end
avgRate = sumRate/N;
end

function [slotRate,leakLic,leakUn,txBest,userRate,diagnostics] = eval_slot_multi_qos_bf(Qslot,WS,WP,WW,w_b,w_wifi,H,...
        f_lic,f_un,f_pbs,f_wifi,c,A2G,n_pbs,n_wifi,Shadow,...
        P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,GammaLic,GammaUn,...
        Pmax_lic,Pmax_un,QoS_target,Bsc_lic,Bsc_un,AO_AP_iter,seedNow,...
        useRayleigh,useShadow,useShadowA2G,Nt,MM_iter,MM_leakFrac,MM_reg_alpha,methodMode,compareMode,stageDebug,forcedAssoc)
global IAPR_COMPENSATION_WEIGHT IAPR_POWER_SCA_ITERS;
if isempty(IAPR_COMPENSATION_WEIGHT) || isempty(IAPR_POWER_SCA_ITERS)
    error('IAPR settings are uninitialized. Run the NumberWUs script.');
end
if ~exist('compareMode','var') || isempty(compareMode), compareMode=0; end
if ~exist('stageDebug','var') || isempty(stageDebug),stageDebug=false;end
if ~exist('forcedAssoc','var'),forcedAssoc=[];end
% MATLAB requires persistent declarations at function scope before executable
% statements, not inside an AO iteration loop.
persistent aoRejectCount aoRejectInfeasible aoRejectRate aoRejectNonfinite
if isempty(aoRejectCount)
    aoRejectCount = 0;
    aoRejectInfeasible = 0;
    aoRejectRate = 0;
    aoRejectNonfinite = 0;
end
% ============================================================
% INNER AO: 3 C-UAV DUAL-BAND INDEPENDENT-BUDGET MRT
% ------------------------------------------------------------
% Fixed Qslot and fixed instantaneous channels:
%   Step 1: dual-band HCG SU association (licensed + unlicensed).
%   Step 2: Hungarian licensed + unlicensed subchannel allocation.
%   Step 3: Unprotected MRT beamforming on BOTH bands.
%   Step 4: Unprotected KKT water-filling on BOTH bands.
%   Step 5: Four-case PU/WU interference EVALUATION ONLY.
%   Step 6: Four-case-guided, same-C-UAV opposite-band compensation
%           and PU/WU protection DIRECTLY INSIDE joint SCA-CVX.
%   Step 7 is the JOINT TRAJECTORY SCA-CVX update in the OUTER AO.
%   Feasibility/rate acceptance is an AO safeguard, NOT Step 7.
% There is NO heuristic redistribution in the protection controller.
%
% The unlicensed band uses its own fixed per-UAV budget Pmax_un; no cross-band transfer is allowed.
%
% These blocks are repeated for AO_AP_iter or until the slot sum-rate
% converges. The previous AO iterate is used in the allocation metric through
% inter-UAV co-channel interference terms,so the loop is not a dummy repeat.
% ============================================================
[HsuL,HsuU,HpuL,HwuU,hp2,hw2,hu2L_all] = gen_multi_channels_vec(...
    Qslot,WS,WP,WW,w_b,w_wifi,H,f_lic,f_un,f_pbs,f_wifi,c,...
    A2G,n_pbs,n_wifi,Shadow,seedNow,useRayleigh,useShadow,useShadowA2G,Nt);
U = size(Qslot,1);
Kglob = size(WS,1);
J = numel(P_PBS_j);
M = numel(P_WIFI_m);
AO_AP_iter = max(1,round(AO_AP_iter));
AO_tol = 1e-4;
txPrev = repmat(struct('users',[],'idxLic',zeros(0,2),'pLic',[],'vLic',{{}},...
                       'idxUn',zeros(0,2),'pUn',[],'vUn',{{}}),U,1);
% The all-silent configuration is a feasible initial accepted AO iterate.
% Every subsequent accepted communication update is checked against the
% SAME realized channels and SAME global two-band sum-rate objective.
slotRateOld = 0;
txBest = txPrev;
slotRateBest = 0;
acceptedAOHistory = nan(AO_AP_iter+1,1);
acceptedAOHistory(1) = 0;
acceptedCount = 0;
diagnostics=struct('transferCount',0,'donorLossMbps',0);
rawBest=txPrev; caseBest=struct('caseId',0,'caseName','silent',...
    'transferCount',0,'transferLog',zeros(0,7),'transferWatts',0,'donorLossMbps',0,...
    'caseCounts',zeros(1,4),'perUserCases',{{}});
for itAO = 1:AO_AP_iter
    % ===== Block 1: user association for fixed Qslot =====
    % Joint HCG: each band's instantaneous channel-vector gains are
    % normalized separately across candidate C-UAVs for each SU.
    % assoc(k) = argmax_u 0.5*(gLic_norm(u,k) + gUn_norm(u,k)).
    % This is channel-gain association, NOT rate/QoS/power optimization.
    assoc = associate_users_highest_channel_gain(HsuL,HsuU);
    if ~isempty(forcedAssoc)
        assert(numel(forcedAssoc)==Kglob && all(forcedAssoc>=1) && ...
            all(forcedAssoc<=U),'Invalid forced association');
        assoc=forcedAssoc(:);
    end
    tx = repmat(struct('users',[],'idxLic',zeros(0,2),'pLic',[],'vLic',{{}},...
                       'idxUn',zeros(0,2),'pUn',[],'vUn',{{}}),U,1);
    for u = 1:U
        tx(u).users = find(assoc == u).';
    end
    %% ===== STEP 2: BOTH dual-band Hungarian subchannel allocations =====
    % No beamforming or power optimization is performed before these
    % licensed AND unlicensed assignment matrices have been constructed.
    rhoLic=cell(U,1); rhoUn=cell(U,1);
    for u=1:U
        users_u=tx(u).users;
        if isempty(users_u),continue;end
        extraNoiseL=previous_interuav_noise_matrix(...
            txPrev,HsuL,u,users_u,J,'lic');
        rhoLic{u}=assign_licensed_vec_extra_noise(...
            HsuL(u,users_u),HpuL(u,:),hp2(users_u),P_PBS_j,...
            sigma2_lic,extraNoiseL,GammaLic,Pmax_lic,Bsc_lic,...
            numel(users_u),J,'hungarian','mm',MM_iter,MM_leakFrac,...
            MM_reg_alpha,Pmax_lic/max(J,1));
        % Every associated SU is eligible on BOTH bands; no QoS gating.
        extraNoiseU=previous_interuav_noise_matrix(...
            txPrev,HsuU,u,users_u,M,'un');
        rhoUn{u}=assign_unlicensed_vec_extra_noise(...
            HsuU(u,users_u),HwuU(u,:),hw2(users_u),P_WIFI_m,...
            sigma2_un,extraNoiseU,GammaUn,Pmax_un,Bsc_un,...
            numel(users_u),M,true(numel(users_u),1),...
            'hungarian','mm',MM_iter,MM_leakFrac,MM_reg_alpha,...
            Pmax_un/max(M,1));
    end
    %% ===== STEP 3: BOTH unprotected MRT beamforming blocks =====
    % Only beam directions and effective gain-to-noise coefficients.
    % PU/WU protection is deliberately NOT imposed here.
    gainLic=cell(U,1); gainUn=cell(U,1);
    for u=1:U
        users_u=tx(u).users;
        if isempty(users_u),continue;end
        [tx(u).idxLic,tx(u).vLic,gainLic{u}]=...
            beamform_unprotected_mrt_given_rho(rhoLic{u},HsuL(u,users_u),...
            hp2(users_u),P_PBS_j,sigma2_lic);
        [tx(u).idxUn,tx(u).vUn,gainUn{u}]=...
            beamform_unprotected_mrt_given_rho(rhoUn{u},HsuU(u,users_u),...
            hw2(users_u),P_WIFI_m,sigma2_un);
    end
    %% ===== STEP 4: BOTH KKT water-filling allocations, NO protection =====
    % Only per-C-UAV per-band transmit power budgets are imposed.
    % GammaLic/GammaUn DO NOT ENTER this KKT stage.
    for u=1:U
        if isempty(tx(u).users),continue;end
        tx(u).pLic=kkt_waterfill_capped_original(...
            gainLic{u},Pmax_lic,Pmax_lic*ones(numel(gainLic{u}),1));
        tx(u).pUn=kkt_waterfill_capped_original(...
            gainUn{u},Pmax_un,Pmax_un*ones(numel(gainUn{u}),1));
    end
    % Raw KKT powers are passed unchanged to Step 5; all PU/WU
    % interference protection is enforced by Step 6 SCA-CVX.
    %% ===== STEP 5: FOUR-CASE INTERFERENCE EVALUATION ONLY =====
    % Classify the raw KKT interference at EACH PU/WU, and attribute
    % licensed/unlicensed violation cases to SUs. Absolutely NO power,
    % beamformer, association, or subchannel is modified here.
    txRaw=tx;
    caseEval=iapr_four_case_evaluation_only(txRaw,HpuL,HwuU,...
        GammaLic,GammaUn);
    assert(compare_tx_numeric_stage(txRaw,tx,1e-14),...
        'IAPR Step 5 must not change raw KKT transmission variables.');

    %% ===== STEP 6: FOUR-CASE GUIDED RAW-KKT PAIR REUSE SCA-CVX =====
    % Determine same-UAV transfer directions from cases, then jointly optimize.
    % Both bands are optimized together with individual leakage limits.
    % A reduction-only candidate is an independent fallback/comparator;
    % it is never used as the power accounting origin for transfers.
    rateFnLocal=@(z)diagnostic_tx_rate(z,HsuL,HsuU,hp2,hw2,...
        P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,Bsc_lic,Bsc_un);
    [tx,caseStats]=iapr_four_case_compensation_sca(...
        txRaw,HsuL,HsuU,HpuL,HwuU,hp2,hw2,...
        P_PBS_j,P_WIFI_m,sigma2_lic,sigma2_un,...
        GammaLic,GammaUn,Pmax_lic,Pmax_un,Bsc_lic,Bsc_un,...
        IAPR_COMPENSATION_WEIGHT,IAPR_POWER_SCA_ITERS,rateFnLocal,caseEval);
    % Preserve rawTx/caseStats only if this protected candidate is accepted.

    %% ===== AO FEASIBILITY & RATE ACCEPTANCE (NOT TRAJECTORY STEP 7) =====
    %% ===== Convergence check for fixed-Qslot AO =====
    slotRateLic = compute_global_sum_rate_band_interuav(tx,HsuL,hp2,P_PBS_j,...
        sigma2_lic,Bsc_lic,'lic');
    slotRateUn  = compute_global_sum_rate_band_interuav(tx,HsuU,hw2,P_WIFI_m,...
        sigma2_un,Bsc_un,'un');
    slotRateNew = slotRateLic + slotRateUn;
    % Integrated Step 6 SCA-CVX enforces per-band interference feasibility.
    % Reject any candidate that fails an explicit feasibility check.
    IlicNow = aggregate_interference_by_channel(tx,HpuL,GammaLic,'lic');
    IunNow = aggregate_interference_by_channel(tx,HwuU,GammaUn,'un');
    candidateFeasible = all(IlicNow(:) <= GammaLic(:)*(1+1e-6)) && ...
        all(IunNow(:) <= GammaUn(:)*(1+1e-6));
    for uu = 1:U
        candidateFeasible = candidateFeasible && ...
            sum(tx(uu).pLic(:)) <= Pmax_lic*(1+1e-6) && ...
            sum(tx(uu).pUn(:)) <= Pmax_un*(1+1e-6);
    end
    % Only accept a complete resource-allocation sweep, never assume that
    % Hungarian, MM, or KKT individually guarantee global improvement.
    % A rejected AO proposal is not a solver error. Hungarian, MM, and
    % clipped KKT blocks do not jointly form a guaranteed ascent step.
    % Retain the incumbent rather than accepting a lower-rate proposal.
    % Terminating immediately avoids expensive, repeatedly rejected sweeps.
    % Avoid printing on every finite-difference/channel-sample evaluation.
    rateDecreased = isfinite(slotRateNew) && ...
        slotRateNew < slotRateBest - 1e-10*max(1,abs(slotRateBest));
    if ~candidateFeasible || ~isfinite(slotRateNew) || rateDecreased
        aoRejectCount = aoRejectCount + 1;
        if ~candidateFeasible
            aoRejectInfeasible=aoRejectInfeasible+1;
            cause='constraint violation';
        elseif ~isfinite(slotRateNew)
            aoRejectNonfinite=aoRejectNonfinite+1;
            cause='nonfinite rate';
        else
            aoRejectRate=aoRejectRate+1;
            cause='rate decrease';
        end
        % Show two representative failures and occasional aggregate statistics.
        % This avoids flooding the console during finite-difference SCA.
        if false % VTC-style concise output; safety checks still enforced
            licRatio=max(IlicNow(:)./max(GammaLic(:),realmin));
            unRatio=max(IunNow(:)./max(GammaUn(:),realmin));
            licBudget=max(arrayfun(@(z)sum(z.pLic(:)),tx))/max(Pmax_lic,realmin);
            unBudget=max(arrayfun(@(z)sum(z.pUn(:)),tx))/max(Pmax_un,realmin);
            fprintf(['Inner AO stopped (%s): candidate %.6g Mbps, ' ...
                'incumbent %.6g Mbps; Ilic %.4g, Iun %.4g, ' ...
                'Plic %.4g, Pun %.4g [ratios; limit 1].\n'], ...
                cause,slotRateNew/1e6,slotRateBest/1e6, ...
                licRatio,unRatio,licBudget,unBudget);
            if mod(aoRejectCount,500)==0
                fprintf('AO rejection totals: infeasible=%d, rate=%d, nonfinite=%d.\n', ...
                    aoRejectInfeasible,aoRejectRate,aoRejectNonfinite);
            end
        end
        if ~stageDebug,diagnostics=struct('transferCount',0,'donorLossMbps',0);end
        break;
    end
    previousAcceptedRate = slotRateBest;
    txBest = tx;
    rawBest = txRaw;
    caseBest = caseStats;
    slotRateBest = max(slotRateBest,slotRateNew);
    acceptedCount = acceptedCount + 1;
    acceptedAOHistory(acceptedCount+1) = slotRateBest;
    txPrev = txBest;
    slotRateOld = slotRateBest;
    if acceptedCount > 1 && ...
            (slotRateBest-previousAcceptedRate)/max(1,abs(previousAcceptedRate)) <= AO_tol
        break;
    end
end
% Diagnostics refer to the ACCEPTED protected AO iterate (not a rejected
% last trial); this avoids using stale raw allocations.
diagnostics=struct('transferCount',caseBest.transferCount,...
    'reallocatedWatts',caseBest.transferWatts,...
    'transferLog',caseBest.transferLog,...
    'caseCounts',caseBest.caseCounts,...
    'donorLossMbps',caseBest.donorLossMbps,'caseId',caseBest.caseId,...
    'caseName',caseBest.caseName,'caseStats',caseBest);
diagnostics.perUserCases=caseBest.perUserCases;
if stageDebug,diagnostics.rawTx=rawBest;end
% Return best safe AO iterate,not necessarily the last one.
% ------------------------------------------------------------------
% Final verification checks after each slot. These assertions do not change
% the algorithm. They only stop the simulation if the selected safe AO iterate
% violates any aggregate interference or per-UAV power-budget constraint.
Ilic_best = aggregate_interference_by_channel(txBest,HpuL,GammaLic,'lic');
Iun_best  = aggregate_interference_by_channel(txBest,HwuU,GammaUn,'un');
assert(all(Ilic_best(:) <= GammaLic(:).*(1+1e-6)),...
    'Licensed aggregate interference violation after Step 6 SCA-CVX.');
assert(all(Iun_best(:) <= GammaUn(:).*(1+1e-6)),...
    'Unlicensed aggregate interference violation after Step 6 SCA-CVX.');
for uu = 1:U
    pLicSum = 0;
    pUnSum  = 0;
    if isfield(txBest(uu),'pLic') && ~isempty(txBest(uu).pLic)
        pLicSum = sum(txBest(uu).pLic(:));
    end
    if isfield(txBest(uu),'pUn') && ~isempty(txBest(uu).pUn)
        pUnSum = sum(txBest(uu).pUn(:));
    end
    assert(pLicSum <= Pmax_lic*(1+1e-6), ...
        'Licensed IAPR power-budget violation.');
    assert(pUnSum <= Pmax_un*(1+1e-6), ...
        'Unlicensed IAPR power-budget violation.');
end
slotRateLic = compute_global_sum_rate_band_interuav(txBest,HsuL,hp2,P_PBS_j,...
    sigma2_lic,Bsc_lic,'lic');
slotRateUn  = compute_global_sum_rate_band_interuav(txBest,HsuU,hw2,P_WIFI_m,...
    sigma2_un,Bsc_un,'un');
slotRate = slotRateLic + slotRateUn;
userRate=compute_global_user_rate_band_interuav(txBest,HsuL,hp2,P_PBS_j,sigma2_lic,Bsc_lic,Kglob,'lic')+ ...
         compute_global_user_rate_band_interuav(txBest,HsuU,hw2,P_WIFI_m,sigma2_un,Bsc_un,Kglob,'un');
% Actual aggregate post-SCA leakage, available for trajectory SCA.
leakLic = aggregate_interference_by_channel(txBest,HpuL,GammaLic,'lic');
leakUn  = aggregate_interference_by_channel(txBest,HwuU,GammaUn,'un');
end

function extraNoise = previous_interuav_noise_matrix(txPrev,HsuFull,servingUAV,users_u,S,bandName)
% Previous-iterate inter-UAV co-channel interference used in the AO
% assignment metric. Size: (#local users) x (#subchannels).
extraNoise = zeros(numel(users_u),S);
if isempty(txPrev)
    return;
end
for kk = 1:numel(users_u)
    kglob = users_u(kk);
    for s = 1:S
        extraNoise(kk,s) = inter_uav_power_same_sc(txPrev,HsuFull,servingUAV,kglob,s,bandName);
    end
end
end

function rho = assign_licensed_vec_extra_noise(Hsu,Hprot,hI,P_I_vec,sigma2,extraNoise,GammaVec,Pmax,Bsc,K,S,allocMode,bfMode,MM_iter,leakFrac,alphaFallback,pRef)
% Licensed assignment with previous-AO inter-UAV interference in the metric.
Rmat = zeros(K,S);
if isempty(extraNoise)
    extraNoise = zeros(K,S);
end
for k = 1:K
    for s = 1:S
        denom = max(hI(k)*P_I_vec(s) + sigma2 + extraNoise(k,s),1e-30);
        if strcmpi(bfMode,'mm') || strcmpi(bfMode,'wmmse') || strcmpi(bfMode,'fp') || strcmpi(bfMode,'safe-drl')
            v = mrt_unit(Hsu{k}); % Initial allocation: no protection
        else
            v = mrt_unit(Hsu{k});
        end
        gSig  = abs(Hsu{k}'*v)^2;
        gLeak = abs(Hprot{s}'*v)^2;
        p_app = Pmax/max(S,1); % No pre-control interference cap
        Rmat(k,s) = Bsc*log2(1 + max(p_app*gSig/denom,0));
    end
end
if strcmpi(allocMode,'greedy')
    pairs = assign_greedy_max(Rmat);
else
    pairs = assign_hungarian_max(Rmat);
end
rho = zeros(K,S);
for ii = 1:size(pairs,1)
    rho(pairs(ii,1),pairs(ii,2)) = 1;
end
end

function rho = assign_unlicensed_vec_extra_noise(Hsu,Hprot,hI,P_I_vec,sigma2,extraNoise,GammaVec,Pmax,Bsc,K,S,needUn,allocMode,bfMode,MM_iter,leakFrac,alphaFallback,pRef)
% Unlicensed assignment with previous-AO inter-UAV interference in the metric.
rho = zeros(K,S);
activeUsers = find(needUn(:));
if isempty(activeUsers) || Pmax <= 0
    return;
end
if isempty(extraNoise)
    extraNoise = zeros(K,S);
end
Ka = numel(activeUsers);
Rmat = zeros(Ka,S);
for aa = 1:Ka
    k = activeUsers(aa);
    for s = 1:S
        denom = max(hI(k)*P_I_vec(s) + sigma2 + extraNoise(k,s),1e-30);
        if strcmpi(bfMode,'mm') || strcmpi(bfMode,'wmmse') || strcmpi(bfMode,'fp') || strcmpi(bfMode,'safe-drl')
            v = mrt_unit(Hsu{k}); % Initial allocation: no protection
        else
            v = mrt_unit(Hsu{k});
        end
        gSig  = abs(Hsu{k}'*v)^2;
        gLeak = abs(Hprot{s}'*v)^2;
        p_app = Pmax/max(S,1); % No pre-control interference cap
        Rmat(aa,s) = Bsc*log2(1 + max(p_app*gSig/denom,0));
    end
end
if strcmpi(allocMode,'greedy')
    pairsLocal = assign_greedy_max(Rmat);
else
    pairsLocal = assign_hungarian_max(Rmat);
end
for ii = 1:size(pairsLocal,1)
    aa = pairsLocal(ii,1);
    s  = pairsLocal(ii,2);
    rho(activeUsers(aa),s) = 1;
end
end

function Ruser = compute_global_user_rate_band_interuav(tx,HsuFull,hI,P_I_vec,sigma2,Bsc,Kglob,bandName)
% Returns per-global-user rates for one band including inter-UAV co-channel interference.
Ruser = zeros(Kglob,1);
U = numel(tx);
for u = 1:U
    if strcmpi(bandName,'lic')
        idx = tx(u).idxLic; p = tx(u).pLic; vList = tx(u).vLic;
    else
        idx = tx(u).idxUn;  p = tx(u).pUn;  vList = tx(u).vUn;
    end
    users_u = tx(u).users;
    for ell = 1:size(idx,1)
        local_k = idx(ell,1);
        sc      = idx(ell,2);
        kglob   = users_u(local_k);
        v       = vList{ell};
        signal = p(ell) * abs(HsuFull{u,kglob}' * v)^2;
        denom  = hI(kglob)*P_I_vec(sc) + sigma2;
        denom  = denom + inter_uav_power_same_sc(tx,HsuFull,u,kglob,sc,bandName);
        denom  = max(denom,1e-30);
        SINR = signal/denom;
        Ruser(kglob) = Ruser(kglob) + Bsc*log2(1 + max(SINR,0));
    end
end
end

function sumRate = compute_global_sum_rate_band_interuav(tx,HsuFull,hI,P_I_vec,sigma2,Bsc,bandName)
% Sum-rate for one band including inter-UAV co-channel interference.
sumRate = 0;
U = numel(tx);
for u = 1:U
    if strcmpi(bandName,'lic')
        idx = tx(u).idxLic; p = tx(u).pLic; vList = tx(u).vLic;
    else
        idx = tx(u).idxUn;  p = tx(u).pUn;  vList = tx(u).vUn;
    end
    users_u = tx(u).users;
    for ell = 1:size(idx,1)
        local_k = idx(ell,1);
        sc      = idx(ell,2);
        kglob   = users_u(local_k);
        v       = vList{ell};
        signal = p(ell) * abs(HsuFull{u,kglob}' * v)^2;
        denom  = hI(kglob)*P_I_vec(sc) + sigma2;
        denom  = denom + inter_uav_power_same_sc(tx,HsuFull,u,kglob,sc,bandName);
        denom  = max(denom,1e-30);
        SINR = signal/denom;
        sumRate = sumRate + Bsc*log2(1 + max(SINR,0));
    end
end
end

function Iuav = inter_uav_power_same_sc(tx,HsuFull,servingUAV,victimUserGlobal,sc,bandName)
% Interference at victimUserGlobal caused by all other UAVs using the same subchannel.
Iuav = 0;
U = numel(tx);
for u2 = 1:U
    if u2 == servingUAV
        continue;
    end
    if strcmpi(bandName,'lic')
        idx2 = tx(u2).idxLic; p2 = tx(u2).pLic; vList2 = tx(u2).vLic;
    else
        idx2 = tx(u2).idxUn;  p2 = tx(u2).pUn;  vList2 = tx(u2).vUn;
    end
    for ell2 = 1:size(idx2,1)
        sc2 = idx2(ell2,2);
        if sc2 == sc
            v2 = vList2{ell2};
            hInterf = HsuFull{u2,victimUserGlobal};
            Iuav = Iuav + p2(ell2) * abs(hInterf' * v2)^2;
        end
    end
end
end

function I = aggregate_interference_by_channel(tx,Hprot,GammaVec,bandName)
% Aggregate leakage from all UAVs to each protected receiver/channel.
S = numel(GammaVec);
I = zeros(S,1);
for u = 1:numel(tx)
    [idx,p,vList] = get_band_fields(tx,u,bandName);
    if isempty(idx),continue; end
    for ell = 1:size(idx,1)
        sc = idx(ell,2);
        if sc < 1 || sc > S
            continue;
        end
        v = vList{ell};
        gLeak = abs(Hprot{u,sc}' * v)^2;
        I(sc) = I(sc) + p(ell) * gLeak;
    end
end
end

function [idx,p,vList] = get_band_fields(tx,u,bandName)
if strcmpi(bandName,'lic')
    idx = tx(u).idxLic;
    p = tx(u).pLic(:);
    vList = tx(u).vLic;
else
    idx = tx(u).idxUn;
    p = tx(u).pUn(:);
    vList = tx(u).vUn;
end
end

function tx = set_band_power(tx,u,bandName,p)
if strcmpi(bandName,'lic')
    tx(u).pLic = p(:);
else
    tx(u).pUn = p(:);
end
end

function assoc = associate_users_highest_channel_gain(HsuL,HsuU)
% Dual-band HCG association: consider BOTH licensed and unlicensed gains.
% For each SU k and UAV u:
%   gLic(u,k)=||hLic(u,k)||_2^2; gUn(u,k)=||hUn(u,k)||_2^2.
% Normalize each BAND separately across the candidate UAVs for this SU.
% The common serving UAV is argmax_u 0.5*(gLic_norm + gUn_norm).
% All-zero band gains contribute 0; MATLAB's max breaks ties by UAV index.
% This function is the ONLY active association rule in Step 1.
% The remaining AO blocks and both Hungarian assignments are unchanged.
assert(iscell(HsuL) && iscell(HsuU) && isequal(size(HsuL),size(HsuU)), ...
    'Licensed and unlicensed SU channel arrays must have identical sizes.');
[U,K] = size(HsuL);
gLic = zeros(U,K);
gUn  = zeros(U,K);
for u = 1:U
    for k = 1:K
        hL = HsuL{u,k};
        hU = HsuU{u,k};
        gLic(u,k) = real(hL(:)' * hL(:));
        gUn(u,k)  = real(hU(:)' * hU(:));
    end
end
assert(all(isfinite(gLic(:))) && all(isfinite(gUn(:))) && ...
       all(gLic(:)>=0) && all(gUn(:)>=0), ...
       'Nonfinite or invalid dual-band channel gain in association.');
normLic = zeros(U,K);
normUn  = zeros(U,K);
for k = 1:K
    maxLic = max(gLic(:,k));
    maxUn  = max(gUn(:,k));
    if maxLic > 0
        normLic(:,k) = gLic(:,k) / maxLic;
    end
    if maxUn > 0
        normUn(:,k) = gUn(:,k) / maxUn;
    end
end
metric = 0.5 * (normLic + normUn);
[~,assoc] = max(metric,[],1);
assoc = assoc(:);
end

function Q = project_multi_trajectory(Q,area,stepMax,q_start_all,q_end_all,projIter)
U = size(Q,1);
for u = 1:U
    Qu = squeeze(Q(u,:,:));
    Qu = project_full_trajectory(Qu,area,stepMax,q_start_all(u,:),q_end_all(u,:),projIter);
    Q(u,:,:) = Qu;
end
end

function [HsuL,HsuU,HpuL,HwuU,hp2,hw2,hu2L_all] = gen_multi_channels_vec(...
    Qslot,WS,WP,WW,w_b,w_wifi,H,f_lic,f_un,f_pbs,f_wifi,c,...
    A2G,n_pbs,n_wifi,Shadow,seedNow,useRayleigh,useShadow,useShadowA2G,Nt)
U = size(Qslot,1);
K = size(WS,1);
J = size(WP,1);
M = size(WW,1);
HsuL = cell(U,K);
HsuU = cell(U,K);
HpuL = cell(U,J);
HwuU = cell(U,M);
hu2L_all = zeros(U,K);
rng(seedNow + 555,'twister');
[hp2,hw2] = gen_terrestrial_interference_channels(WS,w_b,w_wifi,f_pbs,f_wifi,c,...
    n_pbs,n_wifi,Shadow,useRayleigh,useShadow);
for u = 1:U
    rng(seedNow + 10000*u,'twister');
    q = Qslot(u,:);
    for k = 1:K
        gL = a2g_gain_alhourani(q,WS(k,:),H,f_lic,c,A2G,useShadowA2G,Shadow.a2g_su_z(k));
        gU = a2g_gain_alhourani(q,WS(k,:),H,f_un,c,A2G,useShadowA2G,Shadow.a2g_su_z(k));
        HsuL{u,k} = gen_miso_vector(gL,Nt,useRayleigh);
        HsuU{u,k} = gen_miso_vector(gU,Nt,useRayleigh);
        hu2L_all(u,k) = norm(HsuL{u,k})^2;
    end
    for j = 1:J
        g = a2g_gain_alhourani(q,WP(j,:),H,f_lic,c,A2G,useShadowA2G,Shadow.a2g_pu_z(j));
        HpuL{u,j} = gen_miso_vector(g,Nt,useRayleigh);
    end
    for m = 1:M
        g = a2g_gain_alhourani(q,WW(m,:),H,f_un,c,A2G,useShadowA2G,Shadow.a2g_wu_z(m));
        HwuU{u,m} = gen_miso_vector(g,Nt,useRayleigh);
    end
end
% Estimated channel model for the imperfect-CSI study only.
% Hhat=sqrt(1-psi^2)*H + psi*E, where E is independent circular-Gaussian
% with per-antenna power matched to ||H||^2/Nt. All other studies set psi=0.
% The realized physical channels remain generated from psi=0 for evaluation.
global IAPR_CSI_PSI;
if ~isempty(IAPR_CSI_PSI) && IAPR_CSI_PSI>0
    psi=IAPR_CSI_PSI;
    assert(psi>=0 && psi<=1,'CSI uncertainty must be between zero and one.');
    rng(seedNow+900000,'twister');
    for uu=1:U
        for kk=1:K
            HsuL{uu,kk}=iapr_estimate_channel(HsuL{uu,kk},psi);
            HsuU{uu,kk}=iapr_estimate_channel(HsuU{uu,kk},psi);
            hu2L_all(uu,kk)=norm(HsuL{uu,kk})^2;
        end
        for jj=1:J
            HpuL{uu,jj}=iapr_estimate_channel(HpuL{uu,jj},psi);
        end
        for mm=1:M
            HwuU{uu,mm}=iapr_estimate_channel(HwuU{uu,mm},psi);
        end
    end
end

end

function h = gen_miso_vector(gLarge,Nt,useRayleigh)
% MISO channel vector Nt x 1. The expected norm^2 is approximately Nt*gLarge.
% This gives array gain to both MRT and MM while retaining spatial DoF.
if useRayleigh
    h = sqrt(max(gLarge,0)) * (randn(Nt,1) + 1j*randn(Nt,1))/sqrt(2);
else
    h = sqrt(max(gLarge,0)) * ones(Nt,1);
end
end

function [hp2,hw2] = gen_terrestrial_interference_channels(WS,w_b,w_wifi,f_pbs,f_wifi,c,...
    n_pbs,n_wifi,Shadow,useRayleigh,useShadow)
K = size(WS,1);
hp2 = zeros(K,1);
hw2 = zeros(K,1);
PL1_pbs_dB  = 20*log10(4*pi*f_pbs/c);
PL1_wifi_dB = 20*log10(4*pi*f_wifi/c);
for k=1:K
    d = max(norm(w_b - WS(k,:)),1.0);
    Xp = 0;
    if useShadow,Xp = Shadow.pbs_su_dB(k); end
    PL = PL1_pbs_dB + 10*n_pbs*log10(d) + Xp;
    g  = 10^(-PL/10);
    if useRayleigh
        z = (randn + 1j*randn)/sqrt(2);
        hp2(k) = g * abs(z)^2;
    else
        hp2(k) = g;
    end
    d = max(norm(w_wifi - WS(k,:)),1.0);
    Xw = 0;
    if useShadow,Xw = Shadow.wifi_su_dB(k); end
    PL = PL1_wifi_dB + 10*n_wifi*log10(d) + Xw;
    g  = 10^(-PL/10);
    if useRayleigh
        z = (randn + 1j*randn)/sqrt(2);
        hw2(k) = g * abs(z)^2;
    else
        hw2(k) = g;
    end
end
end
%% ============================================================
%                  VECTOR BF SLOT ALGORITHMS
%% ============================================================

function [idxList,vList,a_list]=beamform_unprotected_mrt_given_rho(...
        rho,Hsu,hI,P_I_vec,sigma2)
% Strict Stage 3: direct unit-norm MRT; no power, no Gamma constraints.
global AIIBPC_BEAM_CALLS;
[~,S]=size(rho); idxList=zeros(0,2);vList={};a_list=[];
for sc=1:S
    k=find(rho(:,sc)==1,1);
    if isempty(k),continue;end
    denom=max(hI(k)*P_I_vec(sc)+sigma2,1e-30);
    v=mrt_unit(Hsu{k});
    gSig=abs(Hsu{k}'*v)^2;
    if ~isempty(AIIBPC_BEAM_CALLS), AIIBPC_BEAM_CALLS=AIIBPC_BEAM_CALLS+1; end
    idxList(end+1,:)=[k,sc]; %#ok<AGROW>
    vList{end+1,1}=v; %#ok<AGROW>
    a_list(end+1,1)=max(gSig/denom,1e-30); %#ok<AGROW>
end
end

function v = mrt_unit(h)
nh = norm(h);
if nh < 1e-30
    v = ones(numel(h),1)/sqrt(numel(h));
else
    v = h/nh;
end
end

function p = kkt_waterfill_capped_original(a,Ptot,pcap)
L = numel(a);
p = zeros(L,1);
if L==0 || Ptot<=0,return; end
a = max(a(:),1e-30);
pcap = max(pcap(:),0);
if isfinite(sum(pcap)) && sum(pcap) <= Ptot
    p = pcap;
    return;
end
lam_lo = 1e-12;
lam_hi = 1e12;
for it = 1:100
    lam = 0.5*(lam_lo + lam_hi);
    p_try = max(0,1./lam - 1./a);
    p_try = min(p_try,pcap);
    if sum(p_try) > Ptot
        lam_lo = lam;
    else
        lam_hi = lam;
    end
end
p = max(0,1./lam_hi - 1./a);
p = min(p,pcap);
s = sum(p);
if s > Ptot && s > 0
    p = p * (Ptot/s);
end
end

function pairs = assign_greedy_max(score)
[R,C] = size(score);
L = min(R,C);
pairs = zeros(0,2);
if L == 0
    return;
end
usedR = false(R,1);
usedC = false(C,1);
for ell = 1:L
    bestVal = -inf;
    bestR = 0;
    bestC = 0;
    for r = 1:R
        if usedR(r),continue; end
        for cc = 1:C
            if usedC(cc),continue; end
            if score(r,cc) > bestVal
                bestVal = score(r,cc);
                bestR = r;
                bestC = cc;
            end
        end
    end
    if bestR == 0
        break;
    end
    pairs = [pairs; bestR,bestC]; %#ok<AGROW>
    usedR(bestR) = true;
    usedC(bestC) = true;
end
end

function pairs = assign_hungarian_max(score)
% Exact maximum-weight rectangular Hungarian assignment (one-to-one).
% If matchpairs is absent, use an O(n^2*m) shortest-augmenting-path
% implementation, NOT factorial enumeration (12! is impractical).
if isempty(score)
    pairs=zeros(0,2);
    return;
end
if exist('matchpairs','file') == 2
    bigM=1e12;
    pairs=matchpairs(-score,bigM,'min');
    pairs=sortrows(pairs,1);
else
    pairs=assign_rectangular_hungarian_min(-score);
end
end

function pairs=assign_rectangular_hungarian_min(cost)
% Minimizes total assignment cost for arbitrary finite R-by-C matrix.
% Based on shortest augmenting paths and row/column dual potentials.
% One match per row if R<=C; otherwise one match per column.
[R,C]=size(cost);
if R==0 || C==0
    pairs=zeros(0,2);
    return;
end
assert(all(isfinite(cost(:))), 'Hungarian cost matrix must be finite.');
transposed=false;
if R>C
    cost=cost.';
    [R,C]=size(cost);
    transposed=true;
end
u=zeros(R+1,1); v=zeros(C+1,1);
p=zeros(C+1,1); way=zeros(C+1,1);
for i=1:R
    p(1)=i;
    j0=1;
    minv=inf(C+1,1);
    used=false(C+1,1);
    while true
        used(j0)=true;
        i0=p(j0);
        delta=inf;
        j1=0;
        for j=2:C+1
            if ~used(j)
                cur=cost(i0,j-1)-u(i0+1)-v(j);
                if cur<minv(j)
                    minv(j)=cur;
                    way(j)=j0;
                end
                if minv(j)<delta
                    delta=minv(j);
                    j1=j;
                end
            end
        end
        assert(isfinite(delta) && j1>=2,'Hungarian augmenting path failed.');
        for j=1:C+1
            if used(j)
                u(p(j)+1)=u(p(j)+1)+delta;
                v(j)=v(j)-delta;
            else
                minv(j)=minv(j)-delta;
            end
        end
        j0=j1;
        if p(j0)==0
            break;
        end
    end
    while true
        j1=way(j0);
        p(j0)=p(j1);
        j0=j1;
        if j0==1
            break;
        end
    end
end
pairs=zeros(R,2);
for j=2:C+1
    if p(j)>0
        pairs(p(j),:)=[p(j),j-1];
    end
end
assert(all(pairs(:,2)>=1),'Hungarian failed to cover every row.');
if transposed
    pairs=pairs(:,[2 1]);
end
pairs=sortrows(pairs,1);
end

function Q = project_full_trajectory(Q,area,stepMax,q_start,q_end,projIter)
N = size(Q,1);
Q(:,1) = min(max(Q(:,1),0),area);
Q(:,2) = min(max(Q(:,2),0),area);
Q(1,:) = q_start;
Q(N,:) = q_end;
for it = 1:projIter
    Q(1,:) = q_start;
    for n = 2:N
        d = Q(n,:) - Q(n-1,:);
        nd = norm(d);
        if nd > stepMax
            Q(n,:) = Q(n-1,:) + stepMax * d / max(nd,1e-12);
        end
        Q(n,1) = min(max(Q(n,1),0),area);
        Q(n,2) = min(max(Q(n,2),0),area);
    end
    Q(N,:) = q_end;
    for n = N-1:-1:1
        d = Q(n,:) - Q(n+1,:);
        nd = norm(d);
        if nd > stepMax
            Q(n,:) = Q(n+1,:) + stepMax * d / max(nd,1e-12);
        end
        Q(n,1) = min(max(Q(n,1),0),area);
        Q(n,2) = min(max(Q(n,2),0),area);
    end
    Q(1,:) = q_start;
    Q(N,:) = q_end;
end
end
%% ============================================================
%                  A2G GAIN
%% ============================================================

function g = a2g_gain_alhourani(q,w,H,f,c,A2G,useShadowA2G,z)
d2 = norm(q - w);
d3 = sqrt(d2^2 + H^2);
theta = atan2d(H,max(d2,1e-9));
P_LoS = 1 / (1 + A2G.a * exp(-A2G.b * (theta - A2G.a)));
P_NLoS = 1 - P_LoS;
FSPL_dB = 20*log10(4*pi*f*d3/c);
if useShadowA2G
    sig_dB = sqrt(P_LoS*A2G.sigmaLoS_dB^2 + P_NLoS*A2G.sigmaNLoS_dB^2);
    sh_dB  = sig_dB * z;
else
    sh_dB = 0;
end
eta_dB = P_LoS*A2G.etaLoS_dB + P_NLoS*A2G.etaNLoS_dB;
PL_dB = FSPL_dB + eta_dB + sh_dB;
g = 10^(-PL_dB/10);
end

function r=diagnostic_tx_rate(tx,HL,HU,hp2,hw2,Ppbs,Pwifi,nL,nU,bL,bU)
global AIIBPC_RATE_CALLS;
if ~isempty(AIIBPC_RATE_CALLS), AIIBPC_RATE_CALLS=AIIBPC_RATE_CALLS+1; end
r=compute_global_sum_rate_band_interuav(tx,HL,hp2,Ppbs,nL,bL,'lic')+ ...
  compute_global_sum_rate_band_interuav(tx,HU,hw2,Pwifi,nU,bU,'un');
end

function ok=ai_ibpc_is_feasible(tx,HP,HW,GL,GU,PL,PU)
IL=aggregate_interference_by_channel(tx,HP,GL,'lic');
IU=aggregate_interference_by_channel(tx,HW,GU,'un');
ok=all(IL(:)<=GL(:).*(1+1e-7)) && ...
   all(IU(:)<=GU(:).*(1+1e-7));
for u=1:numel(tx)
    ok=ok && sum(tx(u).pLic(:))<=PL*(1+1e-7) && ...
             sum(tx(u).pUn(:))<=PU*(1+1e-7);
end
end

function caseEval=iapr_four_case_evaluation_only(txRaw,HP,HW,GL,GU)
IL=aggregate_interference_by_channel(txRaw,HP,GL,'lic');
IU=aggregate_interference_by_channel(txRaw,HW,GU,'un');
nL=IL(:)./max(GL(:),realmin);
nU=IU(:)./max(GU(:),realmin);
highL=any(nL>1+1e-9);
highU=any(nU>1+1e-9);
if highL && ~highU
    caseId=1; caseName='licensed-high-only';
elseif ~highL && highU
    caseId=2; caseName='unlicensed-high-only';
elseif highL && highU
    caseId=3; caseName='both-high';
else
    caseId=4; caseName='neither-high';
end
[perUserCases,caseCounts]=iapr_classify_sus_v2(txRaw,IL,IU,GL,GU);
caseEval=struct('caseId',caseId,'caseName',caseName,...
    'licensedHigh',highL,'unlicensedHigh',highU,...
    'licensedInterference',IL,'unlicensedInterference',IU,...
    'normLeakLic',nL,'normLeakUn',nU,...
    'perUserCases',{perUserCases},'caseCounts',caseCounts);
assert(sum(caseCounts)==sum(arrayfun(@(z)numel(z.users),txRaw)),...
    'Four-case classification must account for every associated SU.');
end

function [casesByU,counts]=iapr_classify_sus_v2(txRaw,IL,IU,GL,GU)
% Same four-case ordering as the user-approved diagram, NOT legacy order.
casesByU=cell(numel(txRaw),1);
counts=zeros(1,4);
unsafeL=IL(:)>GL(:).*(1+1e-9);
unsafeU=IU(:)>GU(:).*(1+1e-9);
for u=1:numel(txRaw)
    nk=numel(txRaw(u).users);
    hitL=false(nk,1);hitU=false(nk,1);
    [idx,p]=get_band_fields(txRaw,u,'lic');
    for e=1:size(idx,1)
        if p(e)>0 && unsafeL(idx(e,2)),hitL(idx(e,1))=true;end
    end
    [idx,p]=get_band_fields(txRaw,u,'un');
    for e=1:size(idx,1)
        if p(e)>0 && unsafeU(idx(e,2)),hitU(idx(e,1))=true;end
    end
    cases=4*ones(nk,1);
    cases(hitL & ~hitU)=1;
    cases(~hitL & hitU)=2;
    cases(hitL & hitU)=3;
    casesByU{u}=cases;
    for c=1:4,counts(c)=counts(c)+nnz(cases==c);end
end
end

%% ========================================================================
% STEP 6: RAW-KKT PAIRWISE POWER REUSE WITH JOINT PROTECTION
%% ========================================================================
function [tx,stats]=iapr_four_case_compensation_sca(txRaw,HL,HU,HP,HW,...
    hPBS,hWIFI,Ppbs,Pwifi,nL,nU,GL,GU,PL,PU,BL,BU,lambda,maxIter,rateFn,caseEval)
% lambda is retained for interface compatibility; objective is unweighted sum rate.
mdl=iapr_build_scheduled_model(txRaw,HL,HU,HP,HW,...
    hPBS,hWIFI,Ppbs,Pwifi,nL,nU,GL,GU,PL,PU,BL,BU);
referenceRate=rateFn(txRaw);
assert(abs(iapr_model_sumrate_mbps(mdl,mdl.p0)*1e6-referenceRate)<=...
    1e-6*max(1,abs(referenceRate)), 'Rate model mismatch.');
Lraw=mdl.Leak*mdl.p0;
Lstep5=[caseEval.normLeakLic(:);caseEval.normLeakUn(:)];
assert(numel(Lraw)==numel(Lstep5) && all(abs(Lraw-Lstep5)<=...
    1e-6*max([1;abs(Lstep5)])), 'Leakage model mismatch.');
unsafe=Lstep5>1+1e-9;
offending=any(mdl.Leak(unsafe,:)>0,1).' & mdl.p0>0;
[p,stats]=iapr_pair_reuse_optimizer(mdl,offending,maxIter);
tx=iapr_tx_from_vector(txRaw,mdl,p);
assert(ai_ibpc_is_feasible(tx,HP,HW,GL,GU,PL,PU),'Final pair-reuse power infeasible.');
assert(abs(rateFn(tx)-iapr_model_sumrate_mbps(mdl,p)*1e6)<=...
    1e-6*max(1,abs(rateFn(tx))), 'Final rate model mismatch.');
stats.caseId=caseEval.caseId;stats.caseName=caseEval.caseName;
stats.caseCounts=caseEval.caseCounts;stats.perUserCases=caseEval.perUserCases;
stats.step5Evaluation=caseEval;
% Ordered pair counts include IV-IV and pairs without both scheduled bands.
stats.pairCaseCounts=zeros(4,4);
for uu=1:numel(caseEval.perUserCases)
    cc=caseEval.perUserCases{uu};
    for kk=1:numel(cc)
        for ll=1:numel(cc)
            if kk~=ll,stats.pairCaseCounts(cc(kk),cc(ll))=stats.pairCaseCounts(cc(kk),cc(ll))+1;end
        end
    end
end
stats.licensedHigh=caseEval.licensedHigh;
stats.unlicensedHigh=caseEval.unlicensedHigh;stats.rawRate=referenceRate;
stats.finalRate=rateFn(tx);
end

function [p,stats]=iapr_pair_reuse_optimizer(mdl,offending,maxIter)
% V5: four cases determine directions; no direction permutations or CVX
% calls inside the pair enumeration. Compatible disjoint user pairs are
% selected by a deterministic numeric score, then solved JOINTLY.
S=mdl.S;K=mdl.K;raw=mdl.p0(:);offending=logical(offending(:));
userMap=mdl.UserBand(1:K,:)+mdl.UserBand(K+1:2*K,:);
rawR=iapr_model_stream_rates_mb(mdl,raw);rawTotal=userMap*rawR;
patterns=iapr_case_directions(mdl,offending);
maxIter=max(1,round(maxIter));
weight=ones(S,1); nsolves=0; accepted=0; rejected=0; attempts=0;
locked=false(S,1); audit=zeros(0,18); logRows=zeros(0,7);
selected=zeros(0,1); floorMap=zeros(0,S);floorRate=zeros(0,1);
baseRules=struct('lower',raw.*double(~offending),'upper',raw);
if S==0
    baseline=raw;p=raw;
elseif ~any(offending)
    % No interference-driven transfers in a wholly nonviolating slot.
    baseline=raw;p=raw;
    for it=1:maxIter
        [trial,ok]=iapr_integrated_power_sca_step(mdl,p,weight);
        nsolves=nsolves+1;
        if ~ok,break;end
        [trial,ok]=iapr_polish_integrated_sca_feasibility(mdl,trial);
        if ~ok || iapr_model_sumrate_mbps(mdl,trial)<iapr_model_sumrate_mbps(mdl,p)-1e-8,break;end
        if norm(trial-p,inf)<1e-9,break;end
        p=trial;accepted=accepted+1;
    end
else
    % Independent comparator/fallback; never the origin of transferred W.
    [baseline,ok,n]=iapr_solve_reuse_candidate(mdl,raw,baseRules);
    nsolves=nsolves+n;
    assert(ok,'IAPR:ReductionReference','Analytic reduction-only reference failed feasibility audit.');
    p=baseline;accepted=1;
    baseR=iapr_model_stream_rates_mb(mdl,baseline);
    baseTotal=userMap*baseR;
    % At most one selected pair per SU. The directions of every eligible
    % pair are evaluated, but not every mutually incompatible pair is used.
    ids=iapr_select_case_pairs(patterns,mdl.K);
    plans=iapr_case_plans(patterns,ids,offending);
    used=0;chosen=[];chosenRules=[];anchor=raw;
    for j=1:numel(plans)
        if used>=maxIter,break;end
        plan=plans(j);ss=plan.source;rr=plan.target;
        rules=baseRules;epsW=1e-7;
        rules.lower(ss)=0;rules.upper(ss)=raw(ss)-epsW;
        rules.lower(rr)=raw(rr)+epsW;rules.upper(rr)=mdl.streamCap(rr);
        if any(rules.lower>rules.upper),continue;end
        E=eye(S);
        rules.le=E(ss,:)+E(rr,:);rules.leRhs=raw(ss)+raw(rr);
        safe=~offending(ss);
        rules.eq=rules.le(safe,:);rules.eqRhs=rules.leRhs(safe);
        pairUsers=unique([mdl.user(ss);mdl.user(rr)]);
        recvUsers=unique(mdl.user(rr));
        rules.rateMap=[userMap(pairUsers,:);userMap(recvUsers,:);E(rr,:);ones(1,S)];
        rules.rateFloor=[baseTotal(pairUsers);max(rawTotal(recvUsers),baseTotal(recvUsers));rawR(rr)+1e-7;sum(baseR)];
        rules.powerFloor=sum(baseline)-1e-8;
        rules.objective='retain';
        % Joint LP, with all selected transfers and all PU/WU constraints.
        % Retry a failed first plan once at the protected expansion point
        % only if the finite SCA call budget permits. Raw accounting stays.
        attempts=attempts+1;
        [trial,ok]=iapr_integrated_power_sca_step(mdl,anchor,weight,rules);
        used=used+1;nsolves=nsolves+1;
        [trial,ok]=iapr_validate_case_trial(mdl,trial,ok,rules,ss,rr,offending,rawR);
        if ~ok && j==1 && used<maxIter && norm(raw-baseline,inf)>1e-9
            [trial,ok]=iapr_integrated_power_sca_step(mdl,baseline,weight,rules);
            used=used+1;nsolves=nsolves+1;
            [trial,ok]=iapr_validate_case_trial(mdl,trial,ok,rules,ss,rr,offending,rawR);
        end
        if ~ok,rejected=rejected+1;continue;end
        % This is a provisional joint solution, not yet an accepted pair
        % transfer. Refine amounts on the SAME plan, never try permutations.
        p=trial;chosen=plan;chosenRules=rules;break;
    end
    if ~isempty(chosen)
        ss=chosen.source;rr=chosen.target;rules=chosenRules;
        rules.objective='rate';rules.powerFloor=max(rules.powerFloor,sum(p)-1e-8);
        while used<maxIter
            [trial,ok]=iapr_integrated_power_sca_step(mdl,p,weight,rules);
            used=used+1;nsolves=nsolves+1;
            [trial,ok]=iapr_validate_case_trial(mdl,trial,ok,rules,ss,rr,offending,rawR);
            if ~ok || iapr_model_sumrate_mbps(mdl,trial)<iapr_model_sumrate_mbps(mdl,p)-1e-8,break;end
            if norm(trial-p,inf)<1e-9,break;end
            p=trial;
        end
        % Accept once, atomically, after joint SCA refinement. No later
        % transfer is allowed to overwrite an accepted stream or rate floor.
        Rnew=iapr_model_stream_rates_mb(mdl,p);totalNew=userMap*Rnew;
        for t=1:numel(ss)
            a=ss(t);b=rr(t);k=mdl.user(a);ell=mdl.user(b);band=mdl.band(a);
            reciprocal=any(mdl.user(ss)==ell & mdl.user(rr)==k & mdl.band(ss)==3-band);
            moved=p(b)-raw(b);discard=max(0,raw(a)-p(a)-moved);
            audit(end+1,:)=[mdl.uav(a),k,ell,band,raw(a),p(a),raw(b),p(b),...
                moved,discard,rawTotal(k),rawTotal(ell),totalNew(k),totalNew(ell),...
                double(offending(a)),double(reciprocal),rawR(b),Rnew(b)]; %#ok<AGROW>
            logRows(end+1,:)=[mdl.uav(a),k,ell,band,band,moved,0]; %#ok<AGROW>
        end
        pu=unique([mdl.user(ss);mdl.user(rr)]);E=eye(S);
        floorMap=[userMap(pu,:);E(rr,:)];floorRate=[totalNew(pu);Rnew(rr)];
        locked([ss;rr])=true;selected=chosen.ids(:);accepted=accepted+1;
    end
end
% The expensive solver-call count is independent of the number of pairs.
assert(nsolves<=maxIter+1,'IAPR:SolverBudget','Block 6 solver budget exceeded.');
Rfinal=iapr_model_stream_rates_mb(mdl,p);finalTotal=userMap*Rfinal;
baseR=iapr_model_stream_rates_mb(mdl,baseline);
assert(iapr_reuse_feasible(mdl,p),'Final reuse result infeasible.');
assert(sum(Rfinal)>=sum(baseR)-1e-7,'Sum rate fell below reduction reference.');
assert(all(floorMap*Rfinal>=floorRate-1e-7),'Previously accepted rate floor lost.');
if any(offending)
    assert(sum(p)>=sum(baseline)-1e-7,'Retained power fell below reduction reference.');
    assert(abs(sum(raw-p)-(sum(max(raw-p,0))-sum(audit(:,9))))<=1e-7,...
        'Raw power conservation audit failed.');
    assert(abs(sum(max(p-raw,0))-sum(audit(:,9)))<=1e-7,'Unaccounted power increase.');
    assert(all(p(~offending & ~locked)>=raw(~offending & ~locked)-1e-8));
end
% Recompute final audit rates: later pairs cannot reduce accepted floors.
for j=1:size(audit,1)
    k=audit(j,2);ell=audit(j,3);band=audit(j,4);u=audit(j,1);
    a=find(mdl.uav==u & mdl.user==k & mdl.band==band,1);
    b=find(mdl.uav==u & mdl.user==ell & mdl.band==band,1);
    assert(abs(p(a)-audit(j,6))<=1e-8 && abs(p(b)-audit(j,8))<=1e-8);
    audit(j,13:14)=[finalTotal(k),finalTotal(ell)];audit(j,18)=Rfinal(b);
    assert(finalTotal(ell)>=rawTotal(ell)-1e-7,'Receiving SU aggregate rate decreased.');
    if audit(j,16),assert(finalTotal(k)>=rawTotal(k)-1e-7,'Reciprocal SU aggregate rate decreased.');end
    % Opposite-band recovery credited once per receiver stream, capped by
    % loss in its originally offending opposite-band stream.
    other=find(mdl.uav==u & mdl.user==ell & mdl.band==3-band & offending,1);
    if ~isempty(other)
        logRows(j,7)=min(max(0,rawR(other)-Rfinal(other)),max(0,Rfinal(b)-rawR(b)));
    end
end
bandDiscard=mdl.BudgetMap*(raw-p);
if any(offending),assert(all(bandDiscard>=-1e-8),'Power transferred across UAV/band.');end
% Offending sources can incur an unavoidable raw-rate loss in ONE-WAY
% protection. Reciprocal exchange and every receiver retain raw total rate.
sourceUsers=unique(audit(:,2));
if isempty(sourceUsers),sourceLoss=0;else,sourceLoss=sum(max(0,rawTotal(sourceUsers)-finalTotal(sourceUsers)));end
stats=struct('rawPower',raw,'finalPower',p,'protectedPower',baseline,...
    'reductionOnlyPower',baseline,'firstFeasibleRate',sum(baseR)*1e6,...
    'reductionOnlyRateMbps',sum(baseR),'rawUserRateMbps',mdl.UserBand*rawR,...
    'protectedUserRateMbps',mdl.UserBand*baseR,'finalUserRateMbps',mdl.UserBand*Rfinal,...
    'transferCount',size(audit,1),'transferWatts',sum(audit(:,9)),...
    'transferLog',logRows,'reuseAudit',audit,'donorAudit',audit,...
    'donorLossMbps',sourceLoss,'recoveredRateMbps',sum(logRows(:,7)),...
    'opportunitiesFound',numel(patterns),'pairAttempts',attempts,'pairRejections',rejected,...
    'powerScaSolves',nsolves,'powerScaAccepted',accepted,'powerScaFailures',rejected,...
    'acceptedPatternIndices',selected,'jointPlansAttempted',attempts,'mutualPairCount',sum(audit(:,16))/2,...
    'discardedPower_W',sum(max(0,bandDiscard)),...
    'reductionOnlyDiscarded_W',sum(max(0,mdl.BudgetMap*(raw-baseline))),...
    'licensedReduced_W',sum(max(0,bandDiscard(1:mdl.U))),...
    'unlicensedReduced_W',sum(max(0,bandDiscard(mdl.U+1:end))),...
    'sumRateGainOverReductionMbps',sum(Rfinal)-sum(baseR));
end

function patterns=iapr_case_directions(mdl,offending)
% Flags [licensed high, unlicensed high] are exactly Step-5 SU cases:
% I=[1,0], II=[0,1], III=[1,1], IV=[0,0]. One plan per unordered pair.
% In a band: high->safe; if both high, higher leakage cost->lower cost
% (tie: favor higher marginal desired rate); if neither high, no primary
% move. A safe->safe reverse is allowed ONLY for opposite-band compensation
% of a primary one-way move. No CVX calls in this function.
patterns=struct('source',{},'target',{},'mandatory',{},'score',{},'users',{},'moveScore',{});
raw=mdl.p0(:);offending=logical(offending(:));
if mdl.S==0,return;end
excess=max(0,mdl.Leak*raw-1);
% Prefer a stream contributing more normalized leakage to overloaded rows.
leakCost=mdl.Leak.'*(1+excess);
T=1+mdl.A*raw;D=1+mdl.B*raw;
marginal=mdl.BW(:)/(log(2)*1e6).*(diag(mdl.A)./T-diag(mdl.B)./D);
for u=1:mdl.U
    users=unique(mdl.user(mdl.uav==u));
    for i=1:numel(users)
        for j=i+1:numel(users)
            k=users(i);ell=users(j);a=zeros(2,1);b=zeros(2,1);
            for band=1:2
                q=find(mdl.uav==u & mdl.user==k & mdl.band==band,1);
                r=find(mdl.uav==u & mdl.user==ell & mdl.band==band,1);
                if ~isempty(q)&&~isempty(r),a(band)=q;b(band)=r;end
            end
            ss=zeros(0,1);rr=zeros(0,1);mandatory=false(0,1);
            for band=1:2
                x=a(band);y=b(band);if x==0,continue;end
                if ~offending(x)&&~offending(y),continue;end
                if offending(x)&&~offending(y)
                    source=x;target=y;
                elseif ~offending(x)&&offending(y)
                    source=y;target=x;
                elseif leakCost(x)>leakCost(y)+1e-12 || ...
                    (abs(leakCost(x)-leakCost(y))<=1e-12 && marginal(y)>marginal(x))
                    source=x;target=y;
                elseif leakCost(y)>leakCost(x)+1e-12 || marginal(x)>marginal(y)
                    source=y;target=x;
                else
                    continue; % no preferred leakage/rate direction
                end
                if raw(source)<=1e-7 || mdl.streamCap(target)-raw(target)<=1e-7,continue;end
                ss(end+1,1)=source;rr(end+1,1)=target;mandatory(end+1,1)=true; %#ok<AGROW>
            end
            if isempty(ss),continue;end
            if numel(ss)==1
                other=3-mdl.band(ss(1));x=a(other);y=b(other);
                if x>0 && ~offending(x) && ~offending(y)
                    % I-IV or II-IV (also same-case users where applicable):
                    % optional reciprocal exchange, not arbitrary permutation.
                    if mdl.user(ss(1))==k,source=y;target=x;else,source=x;target=y;end
                    if raw(source)>1e-7 && mdl.streamCap(target)-raw(target)>1e-7
                        ss(end+1,1)=source;rr(end+1,1)=target;mandatory(end+1,1)=false; %#ok<AGROW>
                    end
                end
            end
            movable=min(raw(ss),mdl.streamCap(rr)-raw(rr));
            % Cheap ranking only, not a feasibility proof. Benefit combines
            % desired marginal rate and normalized leakage relief per watt.
            relief=max(0,leakCost(ss)-leakCost(rr))./max(1,leakCost(ss));
            moveScore=movable.*(max(0,marginal(rr))+relief);
            score=sum(moveScore);
            patterns(end+1)=struct('source',ss,'target',rr,'mandatory',mandatory,...
                'score',score,'users',[k;ell],'moveScore',moveScore); %#ok<AGROW>
        end
    end
end
end

function ids=iapr_select_case_pairs(patterns,K)
ids=zeros(0,1);used=false(K,1);
if isempty(patterns),return;end
% Deterministic ties: original enumeration order.
[~,order]=sortrows([-[patterns.score].',(1:numel(patterns)).'],[1 2]);
for j=order(:).'
    u=patterns(j).users;
    if any(used(u)),continue;end
    ids(end+1,1)=j;used(u)=true; %#ok<AGROW>
end
end

function plans=iapr_case_plans(patterns,ids,offending)
% Bounded fallbacks, not per-pair or per-direction search. First try all
% matched case directions together. If needed remove optional safe-band
% compensation moves as a group, then try the strongest primary direction.
plans=struct('source',{},'target',{},'ids',{});
if isempty(ids),return;end
ss=vertcat(patterns(ids).source);rr=vertcat(patterns(ids).target);
mandatory=vertcat(patterns(ids).mandatory);scores=vertcat(patterns(ids).moveScore);
plans(1)=struct('source',ss,'target',rr,'ids',ids);
if any(~mandatory)
    plans(end+1)=struct('source',ss(mandatory),'target',rr(mandatory),'ids',ids);
end
if nnz(mandatory)>1
    primary=find(mandatory & offending(ss));[~,best]=max(scores(primary));t=primary(best);
    % Keep only the ID of the pair owning that strongest primary direction.
    owner=ids(arrayfun(@(j)any(patterns(j).source==ss(t)),ids));
    plans(end+1)=struct('source',ss(t),'target',rr(t),'ids',owner);
end
end

function [p,ok]=iapr_validate_case_trial(mdl,p,ok,rules,ss,rr,offending,rawR)
if ~ok,return;end
[p,ok]=iapr_polish_integrated_sca_feasibility(mdl,p);
if ~ok || ~iapr_check_reuse_rules(mdl,p,rules),ok=false;return;end
raw=mdl.p0(:);gain=p(rr)-raw(rr);loss=raw(ss)-p(ss);
r=iapr_model_stream_rates_mb(mdl,p);
ok=all(gain>=1e-7-1e-8) && all(loss>=gain-1e-8) && ...
    all(abs(loss(~offending(ss))-gain(~offending(ss)))<=1e-8) && ...
    all(r(rr)>rawR(rr)+1e-8);
end

function [p,ok,n]=iapr_solve_reuse_candidate(mdl,anchor,rules)
% Exact retained-power reference for the scheduled model: every stream
% contributes to at most one PU/WU row, and reduction cannot increase any
% UAV/band budget. Then optionally refine rate with the same SCA LP.
% This avoids making the feasible fallback depend on a CVX status or on
% global numerical polishing that can disturb fixed safe-stream powers.
n=0;w=ones(mdl.S,1);
[p,ok]=iapr_exact_reduction_reference(mdl,anchor,rules);
if ~ok,return;end
rules.powerFloor=sum(p)-1e-8;
rules.objective='rate';
[trial,solved]=iapr_integrated_power_sca_step(mdl,p,w,rules);n=1;
if solved
    [trial,feasible]=iapr_polish_integrated_sca_feasibility(mdl,trial);
    if feasible && iapr_check_reuse_rules(mdl,trial,rules) && ...
            iapr_model_sumrate_mbps(mdl,trial)>=iapr_model_sumrate_mbps(mdl,p)-1e-8
        p=trial;
    end
end
% If refinement is rejected, the exact feasible reference remains valid.
ok=iapr_check_reuse_rules(mdl,p,rules);
end

function [p,ok]=iapr_exact_reduction_reference(mdl,raw,rules)
% Fractional knapsack per independent protected receiver: retain watts in
% increasing leakage-per-watt order. This maximizes total retained power
% under 0<=p<=raw, fixed safe powers, and the individual interference
% constraints. It is NOT a protection-first stage for transfer accounting.
raw=raw(:);lo=rules.lower(:);hi=rules.upper(:);L=mdl.Leak;
assert(all(isfinite(L(:))) && all(L(:)>=0) && ...
    all(sum(L>0,1)<=1),'IAPR:ReferenceStructure',...
    'Reduction reference requires nonnegative single-receiver leakage columns.');
assert(all(isfinite(raw)) && all(raw>=0) && all(lo>=0) && ...
    all(lo<=hi) && all(hi<=raw+1e-12) && ...
    all(raw<=mdl.streamCap+1e-8) && ...
    all(mdl.BudgetMap*raw<=mdl.bandBudgets+1e-8),...
    'IAPR:ReferenceInput','Invalid raw KKT reference bounds or budgets.');
p=hi;
for r=1:size(L,1)
    if L(r,:)*p<=1+1e-9,continue;end
    idx=find(L(r,:).'>0 & hi>lo);
    p(idx)=lo(idx);
    fixed=L(r,:)*p;
    assert(fixed<=1+1e-9,'IAPR:ReferenceFixed',...
        'Fixed safe streams exceed the protection threshold.');
    % Tiny numerical margin on overloaded rows only. Safe powers stay fixed.
    remaining=max(0,1-1e-10-fixed);
    [~,order]=sort(L(r,idx),'ascend');
    for j=order(:).'
        e=idx(j);c=L(r,e);
        add=min(hi(e)-lo(e),remaining/c);
        p(e)=lo(e)+add;
        remaining=max(0,remaining-c*add);
    end
end
ok=iapr_check_reuse_rules(mdl,p,rules);
end

function ok=iapr_reuse_feasible(mdl,p)
ok=all(isfinite(p))&&all(p>=-1e-9)&&all(p<=mdl.streamCap+1e-8)&&...
    all(mdl.Leak*p<=1+1e-8)&&all(mdl.BudgetMap*p<=mdl.bandBudgets+1e-8);
end

function ok=iapr_check_reuse_rules(mdl,p,rules)
ok=iapr_reuse_feasible(mdl,p) && all(p>=rules.lower-1e-8) && all(p<=rules.upper+1e-8);
if isfield(rules,'le'),ok=ok&&all(rules.le*p<=rules.leRhs+1e-8);end
if isfield(rules,'eq'),ok=ok&&all(abs(rules.eq*p-rules.eqRhs)<=1e-8);end
if isfield(rules,'rateMap'),ok=ok&&all(rules.rateMap*iapr_model_stream_rates_mb(mdl,p)>=rules.rateFloor-1e-7);end
if isfield(rules,'powerFloor'),ok=ok&&sum(p)>=rules.powerFloor-1e-8;end
end

function mdl=iapr_build_scheduled_model(tx,HL,HU,HP,HW,hPBS,hWIFI,...
    Ppbs,Pwifi,nL,nU,GL,GU,PL,PU,BL,BU)
% Build exact fixed-resource linear received-power and leakage matrices.
U=numel(tx); K=size(HL,2); J=numel(GL); M=numel(GU);
mdl.K=K;mdl.U=U;mdl.J=J;mdl.M=M;
mdl.band=zeros(0,1);mdl.uav=zeros(0,1);mdl.user=zeros(0,1);
mdl.sc=zeros(0,1);mdl.p0=zeros(0,1);beam=cell(0,1);
for u=1:U
    for b=1:2
        if b==1,tag='lic';else,tag='un';end
        [idx,p,v]=get_band_fields(tx,u,tag);
        for e=1:size(idx,1)
            mdl.uav(end+1,1)=u;
            mdl.band(end+1,1)=b;
            mdl.user(end+1,1)=tx(u).users(idx(e,1));
            mdl.sc(end+1,1)=idx(e,2);
            mdl.p0(end+1,1)=p(e);
            beam{end+1,1}=v{e}; %#ok<AGROW>
        end
    end
end
S=numel(mdl.p0);mdl.S=S;
mdl.A=zeros(S,S);mdl.B=zeros(S,S);mdl.BW=zeros(S,1);
mdl.Leak=zeros(J+M,S);mdl.BudgetMap=zeros(2*U,S);
mdl.UserBand=zeros(2*K,S);
mdl.streamCap=zeros(S,1);
for r=1:S
    k=mdl.user(r);sc=mdl.sc(r);b=mdl.band(r);
    if b==1
        HS=HL;Ht=HP;hI=hPBS;PI=Ppbs;noise=nL;
        gamma=GL;bw=BL;offset=0;cap=PL;
    else
        HS=HU;Ht=HW;hI=hWIFI;PI=Pwifi;noise=nU;
        gamma=GU;bw=BU;offset=J;cap=PU;
    end
    mdl.BW(r)=bw;
    mdl.streamCap(r)=cap;
    mdl.UserBand((b-1)*K+k,r)=1;
    mdl.BudgetMap((b-1)*U+mdl.uav(r),r)=1;
    base=max(noise+hI(k)*PI(sc),realmin);
    mdl.Leak(offset+sc,r)=abs(Ht{mdl.uav(r),sc}'*beam{r})^2/...
        max(gamma(sc),realmin);
    for s=1:S
        if mdl.band(s)~=b || mdl.sc(s)~=sc,continue;end
        if s~=r && mdl.uav(s)==mdl.uav(r),continue;end
        gain=abs(HS{mdl.uav(s),k}'*beam{s})^2/base;
        mdl.A(r,s)=gain;
        if s~=r,mdl.B(r,s)=gain;end
    end
end
mdl.bandBudgets=[PL*ones(U,1);PU*ones(U,1)];
end

function tx=iapr_tx_from_vector(tx0,mdl,p)
tx=tx0;
for u=1:mdl.U
    for b=1:2
        if b==1,tag='lic';else,tag='un';end
        own=find(mdl.uav==u & mdl.band==b);
        tx=set_band_power(tx,u,tag,real(p(own)));
    end
end
end

function [pNext,solved]=iapr_integrated_power_sca_step(mdl,pcur,weight,rules)
if nargin<4,rules=struct();end
% CVX-compatible FOUR-CASE-GUIDED SCA (LP convex subproblem).
%
% This is a provably tight, GLOBAL concave minorant of the fixed-resource
% case-weighted sum rate. No CVX log/exp atoms are used: those atoms caused
% repeated internal CVX array-index errors in the user's earlier run.
%
% For each scheduled stream s, with normalized p=cap.*x:
%   R_s = BW_s/ln(2) * [ln(T_s(x)) - ln(D_s(x))],
%   T_s(x) = 1 + A_s*(cap.*x), D_s(x) = 1 + B_s*(cap.*x).
% The concave ln(T) is LOWER bounded by its piecewise-linear chord
% interpolation on a knot set spanning its entire feasible domain.
% The knot set includes the CURRENT T0, hence the bound is TIGHT at xcur.
% The convex -ln(D) is LOWER bounded by its first-order tangent at xcur.
% Consequently, we maximize a GLOBAL lower bound, tight at xcur, subject
% DIRECTLY to all individual PU/WU leakage and per-UAV/per-band budgets.
% Optional transfer equalities and donor/user rate floors are linear
% in the same SCA minorants. No cross-band or cross-UAV watt transfer.
%
% The LP form avoids CVX nonlinear canonicalization and is equivalent to
% a concave piecewise-affine SCA subproblem. It is a *minorant* of the
% original weighted sum rate, not an approximation that can overestimate it.
S=mdl.S;
solved=false;
pNext=pcur;
if S==0,solved=true;return;end
pcur=real(pcur(:));weight=real(weight(:));
assert(numel(pcur)==S && numel(weight)==S && ...
    all(isfinite(pcur)) && all(pcur>=-1e-10) && ...
    all(isfinite(weight)) && all(weight>=0), ...
    'IAPR:PowerSCAInput','Invalid SCA input powers or case weights.');
assert(isequal(size(mdl.A),[S,S]) && isequal(size(mdl.B),[S,S]) && ...
    size(mdl.Leak,2)==S && size(mdl.BudgetMap,2)==S, ...
    'IAPR:PowerSCAShape','SCA model matrix dimensions inconsistent.');

% Normalize unknown powers to x in [0,1], improving CVX numerical scaling.
cap=double(mdl.streamCap(:));
capSafe=max(cap,1e-12);
xcur=pcur./capSafe;
xupper=cap./capSafe;
assert(all(xcur<=xupper+1e-6),'IAPR:PowerSCAInput',...
    'KKT power above per-stream cap in SCA initialization.');
Ahat=bsxfun(@times,double(mdl.A),capSafe.');
Bhat=bsxfun(@times,double(mdl.B),capSafe.');
Lhat=bsxfun(@times,double(mdl.Leak),capSafe.');
Qhat=bsxfun(@times,double(mdl.BudgetMap),capSafe.');
T0=1+Ahat*xcur;
Tmax=1+Ahat*xupper;
D0=1+Bhat*xcur;
assert(all(isfinite(T0)) && all(isfinite(Tmax)) && ...
    all(isfinite(D0)) && all(T0>=1-1e-7) && ...
    all(Tmax>=T0-1e-6) && all(D0>=1-1e-7), ...
    'IAPR:PowerSCAInput','Invalid SINR terms in the SCA model.');
T0=max(T0,1);Tmax=max(Tmax,T0);D0=max(D0,1);

% Exact weighted stream coefficient in Mbps: reward the affected SU
% on its opposite-band scheduled stream during explicit transfer.
rateCoeff=weight.*double(mdl.BW(:))/(log(2)*1e6);
assert(all(rateCoeff>=0) && all(isfinite(rateCoeff)), ...
    'IAPR:PowerSCAInput','Invalid SCA bandwidth/weight coefficients.');

% Build piecewise-log LOWER bounds across every stream's feasible T range.
% Concave ln(T) lies ABOVE the chord between ANY pair of neighboring knots.
% At any feasible T, the minimum of all extended adjacent chord lines
% equals the interpolated lower bound (the chord slopes decrease).
% Include T0 as a knot to ensure tightness of the current SCA expansion.
% Extra local knots improve accuracy without exponential cones.
maxLines=8*S;
rows=zeros(maxLines,1); cols=zeros(maxLines,1);
intercept=zeros(maxLines,1);coeff=zeros(maxLines,S);
nLines=0;
for ss=1:S
    t0=T0(ss);tM=Tmax(ss);
    candidates=[1;sqrt(t0);0.80*t0;0.98*t0;t0;...
        1.02*t0;1.20*t0;sqrt(t0*tM);tM];
    candidates=min(max(candidates,1),tM);
    % Remove numerical duplicates while keeping the EXACT current knot.
    knots=sort(unique(candidates));
    if numel(knots)==1
        % Constant stream: its numerator does not change with power.
        nLines=nLines+1;
        rows(nLines)=nLines;cols(nLines)=ss;
        coeff(nLines,:)=0;
        intercept(nLines)=log(knots(1));
        continue;
    end
    for kk=1:numel(knots)-1
        lo=knots(kk);hi=knots(kk+1);
        if hi<=lo,continue;end
        slope=(log(hi)-log(lo))/(hi-lo);
        nLines=nLines+1;
        rows(nLines)=nLines;cols(nLines)=ss;
        coeff(nLines,:)=slope*Ahat(ss,:);
        intercept(nLines)=log(lo)+slope*(1-lo);
    end
end
rows=rows(1:nLines);cols=cols(1:nLines);
coeff=coeff(1:nLines,:);intercept=intercept(1:nLines);
selector=sparse(rows,cols,ones(nLines,1),nLines,S);
assert(all(isfinite(coeff(:))) && all(isfinite(intercept)), ...
    'IAPR:PowerSCAInput','Nonfinite piecewise SCA coefficients.');

% Tangent minorant to -ln(D_s) expressed as a NUMERIC linear coefficient.
% Constant terms are omitted because they cannot change the optimizer.
denominatorGradient=Bhat.'*(rateCoeff./D0);
% Unweighted rate minorants for user-throughput constraints. Express in
% Mbps, not bit/s, to improve numerical conditioning.
unitCoeff=double(mdl.BW(:))/(log(2)*1e6);
rateLinear=bsxfun(@times,Bhat,unitCoeff./D0);
rateConstant=unitCoeff.*(-log(D0)+(Bhat*xcur)./D0);
if ~isfield(rules,'lower'),rules.lower=zeros(S,1);end
if ~isfield(rules,'upper'),rules.upper=cap;end
lowerX=rules.lower(:)./capSafe;upperX=rules.upper(:)./capSafe;
if any(lowerX>upperX+1e-10),return;end
if isfield(rules,'eq'),eqX=bsxfun(@times,rules.eq,capSafe.');end
if isfield(rules,'le'),leX=bsxfun(@times,rules.le,capSafe.');end
retainObjective=isfield(rules,'objective') && strcmp(rules.objective,'retain');
hasFloors=isfield(rules,'rateMap') && ~isempty(rules.rateMap);
if hasFloors
    floorLn=bsxfun(@times,rules.rateMap,unitCoeff.');
    floorX=rules.rateMap*rateLinear;
    floorConst=rules.rateMap*rateConstant;
end
try
    cvx_begin quiet
        variable x(S) nonnegative
        variable lnLower(S)
        if retainObjective
            maximize(capSafe.'*x)
        else
            maximize(rateCoeff.'*lnLower - denominatorGradient.'*x)
        end
        subject to
            Lhat*x <= 1;             % EVERY individual PU / WU
            Qhat*x <= mdl.bandBudgets;    % separate UAV/band budgets
            x <= xupper;                   % per-stream physical cap
            x >= lowerX;
            x <= upperX;
            selector*lnLower <= coeff*x+intercept;
            if isfield(rules,'eq') && ~isempty(rules.eq)
                eqX*x == rules.eqRhs;
            end
            if isfield(rules,'le') && ~isempty(rules.le)
                leX*x <= rules.leRhs;
            end
            if isfield(rules,'powerFloor')
                capSafe.'*x >= rules.powerFloor;
            end
            if hasFloors
                floorLn*lnLower-floorX*x+floorConst >= rules.rateFloor;
            end
    cvx_end
    solved=(strcmpi(cvx_status,'Solved') || ...
            strcmpi(cvx_status,'Inaccurate/Solved')) && ...
        all(isfinite(x(:))) && all(x(:)>=-1e-7);
    if solved
        pNext=real(x(:)).*capSafe;
        if any(~isfinite(pNext)),solved=false;pNext=pcur;end
    end
catch ME
    % Never bury an implementation/CVX indexing error in thousands of
    % warnings, and never silently publish a fallback result as optimized.
    trace='';
    for ss=1:numel(ME.stack)
        trace=sprintf('%s\n  %s at line %d',trace,...
            ME.stack(ss).name,ME.stack(ss).line);
    end
    try,cvx_clear;catch,end
    error('IAPR:IntegratedSCAFailure',...
        ['Integrated Step-6 SCA-CVX failed (S=%d, lines=%d): %s\n' ...
         'Original MATLAB/CVX stack:%s'],S,nLines,ME.message,trace);
end
end

function [p,ok]=iapr_polish_integrated_sca_feasibility(mdl,p)
% Correct only tiny solver floating-point residuals AFTER SCA optimization.
% No protection-first operation and no change to scheduling/beamforming.
ok=false;
if numel(p)~=mdl.S || any(~isfinite(p)) || any(p< -1e-7)
    return;
end
p=max(0,real(p(:)));
if mdl.S==0,ok=true;return;end
peak=max([1;mdl.Leak*p;...
    (mdl.BudgetMap*p)./max(mdl.bandBudgets,1e-12);...
    p./max(mdl.streamCap,1e-12)]);
if ~isfinite(peak) || peak>1+1e-4
    return; % reject materially infeasible candidate rather than clipping it
end
if peak>1,p=p*((1-1e-9)/peak);end
ok=all(p>=-1e-10) && all(p<=mdl.streamCap+1e-9) && ...
    all(mdl.Leak*p<=1+1e-8) && ...
    all(mdl.BudgetMap*p<=mdl.bandBudgets+1e-9);
end

function R=iapr_model_stream_rates_mb(mdl,p)
if mdl.S==0,R=zeros(0,1);return;end
T=1+mdl.A*p;D=1+mdl.B*p;
R=mdl.BW.*(log(T)-log(D))/(log(2)*1e6);
end

function R=iapr_model_user_rates(mdl,p)
R=mdl.UserBand*iapr_model_stream_rates_mb(mdl,p)*1e6;
end

function F=iapr_model_sumrate_mbps(mdl,p)
F=sum(iapr_model_stream_rates_mb(mdl,p));
end


function iapr_test_pair_reuse()
% Constructed deterministic LP fixtures: not wireless performance results.
mdl=struct('S',4,'K',2,'U',1,'J',2,'M',2,...
    'uav',ones(4,1),'band',[1;1;2;2],'user',[1;2;1;2],...
    'sc',[1;2;1;2],'p0',[.4;.1;.1;.4],...
    'A',diag([10;100;100;10]),'B',zeros(4),'BW',1e6*ones(4,1),...
    'Leak',diag([5;.1;.1;5]),'BudgetMap',[1 1 0 0;0 0 1 1],...
    'bandBudgets',[.5;.5],'streamCap',.5*ones(4,1),'UserBand',eye(4));
% All 16 ordered combinations: check every generated move and presence of
% a positive complementary I-II reciprocal pattern, absence for IV-IV.
flags=[true false;false true;true true;false false];
for c1=1:4
    for c2=1:4
        off=[flags(c1,1);flags(c2,1);flags(c1,2);flags(c2,2)];
        pat=iapr_case_directions(mdl,off);
        assert(numel(pat)<=1);
        if c1==4 && c2==4,assert(isempty(pat));end
        if (c1==1 && c2==2)||(c1==2 && c2==1),assert(numel(pat)==1 && numel(pat.source)==2);end
        for j=1:numel(pat)
            a=pat(j).source;b=pat(j).target;
            assert(all(mdl.band(a)==mdl.band(b)) && all(mdl.user(a)~=mdl.user(b)));
            assert(any(off(a)));
            assert(all(off(a(pat(j).mandatory))));
            if any(~pat(j).mandatory),assert(numel(a)==2 && mdl.user(a(1))==mdl.user(b(2)));end
        end
    end
end
[p,st]=iapr_pair_reuse_optimizer(mdl,[true;false;false;true],4);
assert(st.powerScaSolves<=5);
assert(iapr_reuse_feasible(mdl,p));
assert(st.mutualPairCount==1 && st.transferCount==2,'Expected reciprocal exchange.');
assert(st.discardedPower_W<1e-6 && abs(sum(p)-sum(mdl.p0))<1e-6);
assert(st.sumRateGainOverReductionMbps>0);
% Regression: an overloaded row has two streams on different UAVs;
% the reference must retain the lower-leakage stream first and must leave
% a nonoffending stream exactly unchanged, even at its leakage limit.
ref=mdl;ref.U=2;ref.Leak=[5 2 0 0;0 0 10 0;0 0 0 0.1;0 0 0 0];
ref.BudgetMap=eye(4);ref.bandBudgets=.5*ones(4,1);
lo=ref.p0.*[0;0;1;1];
[pr,ok]=iapr_exact_reduction_reference(ref,ref.p0,struct('lower',lo,'upper',ref.p0));
assert(ok && norm(pr-[.16;.1;.1;.4],inf)<1e-8);
assert(isequal(pr(3:4),ref.p0(3:4)));
% Near-threshold safe row must remain unchanged within the case tolerance.
ref.Leak(2,3)=10*(1+5e-10);
[pr,ok]=iapr_exact_reduction_reference(ref,ref.p0,struct('lower',lo,'upper',ref.p0));
assert(ok && isequal(pr(3:4),ref.p0(3:4)));
% Strong leakage and tiny permissible power, no CVX dependency.
ref.Leak(1,1)=1e12;ref.Leak(1,2)=1e8;
[pr,ok]=iapr_exact_reduction_reference(ref,ref.p0,struct('lower',lo,'upper',ref.p0));
assert(ok && pr(1)<1e-12 && abs(pr(2)-1e-8)<1e-14);
% No safe destination headroom: cannot reuse the offending power.
bad=mdl;bad.Leak=diag([5;10;10;5]);
[p2,st2]=iapr_pair_reuse_optimizer(bad,true(4,1),4);
assert(st2.powerScaSolves<=5);
assert(iapr_reuse_feasible(bad,p2) && st2.transferCount==0 && st2.discardedPower_W>0);
fprintf('V5.1 constructed case rules, reciprocal reuse, analytic reference and fallback tests passed.\n');
end
