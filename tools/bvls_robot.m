function result = bvls_robot(A,b,lower,upper,maxIterations,tolerance)
% MATLAB port of include/bvls.hpp: cold-start active-set bounded LS.
% Same release ordering, bounds, stopping criterion and blocked-column logic.
% MATLAB QR replaces the C++ Givens implementation of each free-set solve.
if nargin < 5, maxIterations = 1000; end
if nargin < 6, tolerance = 1e-10; end
b=b(:); lower=lower(:); upper=upper(:);
[m,n]=size(A);
result=struct('x',zeros(n,1),'status','InvalidInput','iterations',0);
if m<n || n==0 || numel(b)~=m || numel(lower)~=n || numel(upper)~=n || ...
        ~all(isfinite([A(:);b;lower;upper])) || any(lower>upper) || ...
        ~isfinite(tolerance) || tolerance<=0
    return;
end
x=lower; state=-ones(n,1); state(lower==upper)=2;
blocked=false(n,1); order=[];
aNorm=norm(A,'fro'); bNorm=norm(b); rankTolerance=1e-12*aNorm;
while result.iterations<maxIterations
    residual=b-A*x; w=A'*residual;
    threshold=tolerance*max(1,aNorm*(bNorm+norm(residual)));
    violation=0; worst=threshold; release=0;
    for j=1:n
        v=0;
        if state(j)==-1, v=w(j);
        elseif state(j)==1, v=-w(j);
        elseif state(j)==0, v=abs(w(j)); end
        violation=max(violation,v);
        if abs(state(j))==1 && ~blocked(j) && v>worst
            worst=v; release=j;
        end
    end
    if violation<=threshold
        result.status='Converged'; result.x=x; return;
    end
    if release==0
        result.status='NumericalFailure'; result.x=x; return;
    end
    oldState=state(release); state(release)=0;
    order(end+1)=release; first=true;
    while true
        result.iterations=result.iterations+1;
        if result.iterations>maxIterations
            result.status='IterationLimit'; result.x=x; return;
        end
        fixed=state~=0;
        rhs=b-A(:,fixed)*x(fixed);
        [Q,R]=qr(A(:,order),0);
        candidate=x;
        solvable=all(abs(diag(R))>rankTolerance);
        if solvable
            candidate(order)=R\(Q'*rhs);
            solvable=all(isfinite(candidate));
        end
        wrongDirection=first && ((oldState==-1 && candidate(release)<=lower(release)) || ...
            (oldState==1 && candidate(release)>=upper(release)));
        if ~solvable || wrongDirection
            if ~first
                result.status='NumericalFailure'; result.x=x; return;
            end
            state(release)=oldState; order(end)=[]; blocked(release)=true;
            break;
        end
        first=false; step=1; hit=0; hitState=0;
        for j=order
            delta=candidate(j)-x(j);
            if candidate(j)<lower(j) || candidate(j)>upper(j)
                side=1; bound=upper(j);
                if candidate(j)<lower(j), side=-1; bound=lower(j); end
                alpha=(bound-x(j))/delta;
                if alpha<=step
                    step=max(0,min(1,alpha)); hit=j; hitState=side;
                end
            end
        end
        x(order)=max(lower(order),min(upper(order),x(order)+step*(candidate(order)-x(order))));
        blocked(:)=false;
        if hit==0, break; end
        state(hit)=hitState;
        if hitState==-1, x(hit)=lower(hit); else, x(hit)=upper(hit); end
        for j=order
            if x(j)<=lower(j), state(j)=-1;
            elseif x(j)>=upper(j), state(j)=1; end
        end
        order=order(state(order)==0);
    end
end
result.status='IterationLimit'; result.x=x;
end
