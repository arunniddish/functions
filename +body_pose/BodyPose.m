classdef BodyPose

    properties(Access = public)
    end

    properties(Access = private)
    end

    properties(Constant)
    end

    methods

        function obj = BodyPose()
        end

        function [R,t] = rigid_transform_3D(obj, A, B)
            %===================== rigid_transform ==================================
            % This function finds the optimal Rigid/Euclidean transform in 3D space
            % It expects as input a 3xN matrix of 3D points - A,B
            % It returns Rotation(R - 3x3), Translation(t - 3x1)
            %========================================================================

            narginchk(2,2);
            assert(all(size(A) == size(B)));
            %
            [num_rows, num_cols] = size(A);
            if num_rows ~= 3
                error("matrix A is not 3xN, it is %dx%d", num_rows, num_cols)
            end
            %
            [num_rows, num_cols] = size(B);
            if num_rows ~= 3
                error("matrix B is not 3xN, it is %dx%d", num_rows, num_cols)
            end

            % find mean column wise
            centroid_A = mean(A, 2);
            centroid_B = mean(B, 2);
            %
            %     % subtract mean
            Am = A - repmat(centroid_A, 1, num_cols);
            Bm = B - repmat(centroid_B, 1, num_cols);

            % Am = [1 1 0]';
            % Bm = [1 1 0]';

            % calculate covariance matrix (is this the correct terminology?)
            H = Am * Bm';

            %     if rank(H) < 3
            %         error(sprintf("rank of H = %d, expecting 3", rank(H)))
            %     end

            % find rotation
            [U,S,V] = svd(H);
            R = V*U';

            if det(R) < 0
                sprintf("det(R) < R, reflection detected!, correcting for it ...\n");
                V(:,3) = V(:,3) * -1;
                R = V*U';
            end

            t = -R*centroid_A + centroid_B;
        end

        function [keyframes_data, keyframes_index] = keyframes(obj, co_ordinates, start_frame, actuation_time, gait_pattern, n_cycles)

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

        function body_pose_inc = body_pose_calculate(P_prev, P_curr, R_prev)
            % Given: Q (2x4 template corners in body frame), P_prev (2x4), P_curr (2x4)
            centroid_prev = mean(P_prev, 2);
            centroid_curr = mean(P_curr, 2);

            % Step 3A: Direct Body-Frame Pose Increment [dx_b; dy_b; dtheta_b]
            d_pos_b = R_prev' * (centroid_curr - centroid_prev);
            d_theta_b = atan2(sin(theta_curr - theta_prev), cos(theta_curr - theta_prev));
            body_pose_inc = [d_pos_b; d_theta_b];

            % % Step 1 & 2: Absolute orientations via Arun's SVD
            % [U1, ~, V1] = svd(Q * (P_prev - c_prev)');
            % R_prev = V1 * [1, 0; 0, det(V1 * U1')] * U1';
            % theta_prev = atan2(R_prev(2,1), R_prev(1,1));

            % % [U2, ~, V2] = svd(Q * (P_curr - c_curr)');
            % R_curr = V2 * [1, 0; 0, det(V2 * U2')] * U2';
            % theta_curr = atan2(R_curr(2,1), R_curr(1,1));

            % % Step 3A: Direct Body-Frame Pose Increment [dx_b; dy_b; dtheta_b]
            % d_pos_b = R_prev' * (c_curr - c_prev);
            % d_theta_b = atan2(sin(theta_curr - theta_prev), cos(theta_curr - theta_prev));
            % body_pose_inc = [d_pos_b; d_theta_b];

            % % Step 3B: Exact se(2) Arc Displacement via Inverse Left-Jacobian
            % if abs(d_theta_b) > 1e-6
            %     half_th = 0.5 * d_theta_b;
            %     V_inv = [half_th * cot(half_th), half_th; -half_th, half_th * cot(half_th)];
            %     d_pos_arc = V_inv * d_pos_b;
            % else
            %     d_pos_arc = d_pos_b;
            % end
            % body_arc_twist = [d_pos_arc; d_theta_b]; % Divide by dt for velocity twist
        end




        end % Methods
    end % Class




