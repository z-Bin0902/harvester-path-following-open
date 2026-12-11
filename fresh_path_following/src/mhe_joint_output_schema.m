function s = mhe_joint_output_schema(varargin)
%MHE_JOINT_OUTPUT_SCHEMA Independent, versioned joint-MHE logging contract.
s.schema_version="PFCS_JOINT_MHE_V1"; s.schema_code=4101; s.stateCount=4;
s.estimate=struct('schemaCode',1,'valid',2,'xi',3:6,'theta',7:10, ...
    'publishedModeCode',11,'sStar',12,'kappa',13,'refValid',14,'vx',15);
s.estimateNames={'schemaCode','valid','ey','ePsi','vy','r', ...
    'theta1','theta2','theta3','theta4','publishedModeCode','sStar','kappa','refValid','vx'};
s.estimateWidth=15;
s.diagnosticNames={'schemaCode','valid','tTick','intervals','measurementRows', ...
    'solverExitFlag','solveTimeMs','deadlineExceeded','objective', ...
    'arrivalCost','measurementCost','processCost','firstOrderOptimality', ...
    'iterations','functionCount','maxViolation','absorbedMeasurements', ...
    'stateParameterCovarianceNorm','batchEventCount','w1','w2','refValid'};
% Full arrival covariance, interval disturbances, and trajectory are retained.
for i=1:64
    s.diagnosticNames{end+1}=sprintf('arrivalCov%d',i);
end
for i=1:20
    s.diagnosticNames{end+1}=sprintf('windowW%d',i);
end
for i=1:44
    s.diagnosticNames{end+1}=sprintf('windowX%d',i);
end
s.diagnosticWidth=numel(s.diagnosticNames);
end
