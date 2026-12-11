"""Training a walking policy on top of Leika's gait (PPO).

  quadruped_mj_env.py   the training environment: what the policy senses, controls and is scored on
  domain_rand.py        random changes to the model and sensors, so the policy copes with the real robot

Scripts (run from simulation/):
  uv run python -m training.train         train, saving to runs/
  uv run python -m training.eval_policy   watch or measure a trained policy
"""
