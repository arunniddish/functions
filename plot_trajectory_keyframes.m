function plot_trajectory_keyframes(keyframes_data, num_markers)

% Centroid position - (Mean x and Mean y)

for ii = 1:size(keyframes_data,1)
    
    centroid(ii,:) = [mean(keyframes_data(ii,1:3:((num_markers*3)-2))), mean(keyframes_data(ii,2:3:((num_markers*3)-1)))];  % x and y data 

end

figure(1)
plot(centroid(:,1),centroid(:,2),'-ro');

end