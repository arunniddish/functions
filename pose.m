function [dx, dy, dtheta] = pose(co_ordinates, num_markers, keyframes_index)

%[] First thing - calculate global theta for all

Rot = eye(3);
for ii = 1:size(co_ordinates,1)
    
    if ii == 1
        global_rot(ii,:) = reshape(eye(3),[1,9]);
        eul_angle(ii,:) = rotm2eul(eye(3));
    end
    
    if ii ~= 1
        Rot = Rot*reshape(co_ordinates(ii,((num_markers*3)+1):((num_markers*3)+9)),[3,3]);
        eul_angle(ii,:) = rotm2eul(Rot);
        global_rot(ii,:) = reshape(Rot,[1,9]);
    end
    
    
end

for jj = 1:size(keyframes_index,2)-1
    
    BB = [mean(co_ordinates(keyframes_index(jj+1),1:3:((num_markers*3)-2))), mean(co_ordinates(keyframes_index(jj+1),2:3:((num_markers*3)-1))),0];  % x and y data
    AA = [mean(co_ordinates(keyframes_index(jj),1:3:((num_markers*3)-2))), mean(co_ordinates(keyframes_index(jj),2:3:((num_markers*3)-1))),0];  % x and y data
    pose(jj,:) = reshape(global_rot(jj+1,:),[3,3])'*(BB-AA)';
    %     pose(jj,:) = reshape(global_rot(jj+1,:),[3,3])'*[mean(co_ordinates(keyframes_index(jj+1),1:3:((num_markers*3)-2))), mean(co_ordinates(keyframes_index(jj),2:3:((num_markers*3)-1))),0];  % x and y data
    dx(jj) = pose(jj,1);
    dy(jj) = pose(jj,2);
    dtheta(jj) = rad2deg(wrapTo2Pi(eul_angle(jj+1,1)) - wrapTo2Pi(eul_angle(jj,1)));
    
end

end