1. 平时开发

一直在：

cd /home/lixiang/PROJECT/R1PROVRTeleop

git checkout main

这里开发。

例如：

git status
git add .
git commit -m "xxx功能"
git push origin main

保持 GitHub 是完整版本。

2. 需要更新 Gitee 发布版时
第一步：确认最新 main
cd /home/lixiang/PROJECT/R1PROVRTeleop

git checkout main

git pull origin main

确认最新代码。

第二步：切换发布分支
git checkout gitee-public
第三步：重新制作发布内容

因为 Gitee 只需要：

fiveages_r1pro_legubiao_humble_18d_dual_target_wbc
fiveages_r1pro_legubiao_humble_21d_dual_target_wbc
fiveages_r1pro_legubiao_humble_21d_three_target_wbc
r1pro_model_baselines
README.md

所以不要 merge。

直接重建：

git reset --hard main

然后清理不要上传的目录：

rm -rf r1pro_real_robot_vr_compensated_teleop
rm -rf r1pro_ros_ws
rm -rf r1pro_vr_isaac_target_bridge
rm -rf r1pro_vr_real_robot_bridge
rm -rf readme
rm -rf log
rm -rf orin_dump
第四步：检查目录

执行：

ls -d */

应该只剩：

fiveages_r1pro_legubiao_humble_18d_dual_target_wbc/
fiveages_r1pro_legubiao_humble_21d_dual_target_wbc/
fiveages_r1pro_legubiao_humble_21d_three_target_wbc/
r1pro_model_baselines/

再检查：

ls README.md

存在即可。

第五步：提交发布版本
git add \
fiveages_r1pro_legubiao_humble_18d_dual_target_wbc \
fiveages_r1pro_legubiao_humble_21d_dual_target_wbc \
fiveages_r1pro_legubiao_humble_21d_three_target_wbc \
r1pro_model_baselines \
README.md

提交：

git commit -m "Gitee public release"
第六步：强制更新 Gitee
git push gitee gitee-public:main --force

看到：

+ xxxx...xxxx gitee-public -> main (forced update)

说明成功。

以后最简流程

你以后只需要记：

开发：
main
 ↓
git push origin main


发布：
checkout gitee-public

删除私有目录

commit

git push gitee gitee-public:main --force
注意

不要执行：

git push gitee main

否则会再次把：

r1pro_vr_real_robot_bridge
r1pro_vr_isaac_target_bridge
readme
全部历史

推上去。

你现在这个 Gitee 仓库结构是正确的，后续保持这个发布策略即可。