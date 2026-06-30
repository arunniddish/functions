function [keyframes_data, keyframes_index] = keyframes(co_ordinates, start_frame, actuation_time, gait_pattern, n_cycles)

% Pull up last column - this contains timestamp atleast in mycase always

% time_stamp = co_ordinates(:,end);
tracking_data = co_ordinates;
per_gait_time = length(gait_pattern)*actuation_time;

%[3] Keyframes - Position of robot after completion of a gait cycle
% for ii = 1:5
%     full_file_name = fullfile(input_dir,strcat(file_name,num2str(ii),"_trackingdata.mat"));
%     file_data = load(full_file_name);
%     tracking_data = file_data.tracking_data;
%     first_frames(ii,:) = tracking_data(1,:);


% Adjusting time stamp with starting frame as t = 0
tracking_data(:,end) = tracking_data(:,end) - tracking_data(start_frame,end);
for jj = 1:n_cycles
    gait_time = jj*per_gait_time;
    for kk = start_frame:size(tracking_data,1)
        if gait_time>tracking_data(kk,37)
            keyframes_index(jj) = kk-1;
        end
    end
end
keyframes_index = [start_frame keyframes_index];
% all_files_keyframe(ii,:) = keyframes_index;
% keyframes_data{ii} = tracking_data(all_files_keyframe(ii,:),:);
keyframes_data = tracking_data(keyframes_index,:);
% keyframes_index = [];
% end

end

