import {useEffect, useRef, useState} from 'react';
import {Box, ChevronDown, ChevronRight, Maximize2, Minimize2} from 'lucide-react';
import type {IKFeedback, IKPlan, RobotStatus, StreamEvent} from './protocol';
import {createScene, errors, loadPiper, sides} from './ikScene';
import './PiperIK.css';

function xyz(pose?: number[][]) {
  return pose
    ? pose
        .slice(0, 3)
        .map((row) => (row[3] * 100).toFixed(1))
        .join('  /  ')
    : '—';
}

function Viewport({feedback, plan}: {feedback: IKFeedback; plan?: IKPlan}) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const scene = useRef<ReturnType<typeof createScene> | null>(null);
  const [model, setModel] = useState<Awaited<ReturnType<typeof loadPiper>>>();
  const [error, setError] = useState('');
  useEffect(() => {
    let active = true;
    loadPiper().then(
      (value) => {
        if (active) setModel(value);
      },
      () => {
        if (active) setError('Piper model unavailable · Reopen the panel to retry');
      },
    );
    return () => {
      active = false;
    };
  }, []);
  useEffect(() => {
    if (!model) return;
    try {
      scene.current = createScene(canvas.current!, model);
    } catch {
      setError('3D view unavailable · WebGL 2 required');
      return;
    }
    return () => {
      scene.current?.dispose();
      scene.current = null;
    };
  }, [model]);
  useEffect(() => scene.current?.update(feedback, plan), [model, feedback, plan]);
  return (
    <div className="ik-view">
      {error || !model ? (
        <p>{error || 'Loading Piper model…'}</p>
      ) : (
        <>
          <canvas ref={canvas} aria-label="Piper dual-arm 3D view" />
          {sides.map((side) => (
            <span key={side} data-side={side}>
              {side}
            </span>
          ))}
          <div className="ik-presets">
            {(['Top', 'Front', 'Reset'] as const).map((mode) => (
              <button key={mode} onClick={() => scene.current?.view(mode)}>
                {mode}
              </button>
            ))}
          </div>
          <small>Drag to orbit · Right-drag to pan · Ctrl/⌘ + scroll to zoom</small>
        </>
      )}
    </div>
  );
}

export default function PiperIK({
  robot,
  connected,
  events,
}: {
  robot?: RobotStatus;
  connected: boolean;
  events: StreamEvent[];
}) {
  const [open, setOpen] = useState(true);
  const [large, setLarge] = useState(false);
  const feedback =
    connected && !robot?.session_closed && robot?.status !== 'OFF' && robot?.status !== 'FAULT' ? robot?.ik : undefined;
  // Keep the last decision visible during retry inference. The next action clears it, even for gripper-only moves.
  const event = [...events].reverse().find((e) => e.type === 'action' || e.data.ik);
  const plan = feedback ? event?.data.ik : undefined;
  const status = !connected
    ? 'Disconnected'
    : !feedback
      ? 'Waiting for joint feedback'
      : plan?.collision
        ? 'Path collision'
        : plan?.error
          ? 'IK rejected'
          : plan
            ? 'IK solved'
            : 'Live joints';
  return (
    <section className="ik-panel" aria-label="Piper inverse kinematics">
      <div className="ik-header">
        <button aria-expanded={open} onClick={() => setOpen(!open)}>
          {open ? <ChevronDown size={15} /> : <ChevronRight size={15} />} <Box size={16} /> Inverse kinematics
        </button>
        <span className={plan?.error ? 'ik-error' : ''}>
          {plan && event?.data.turn_number ? `Turn ${event.data.turn_number} · ` : ''}
          {status}
        </span>
        {open && feedback && (
          <button aria-label={large ? 'Shrink IK view' : 'Expand IK view'} onClick={() => setLarge(!large)}>
            {large ? <Minimize2 size={15} /> : <Maximize2 size={15} />}
          </button>
        )}
      </div>
      {open && feedback && (
        <>
          <div className={`ik-body ${large ? 'ik-large' : ''}`}>
            {sides.every((side) => feedback.arms[side].joints_rad) ? (
              <Viewport feedback={feedback} plan={plan} />
            ) : (
              <div className="ik-view">Restart the station GUI to load joint angles.</div>
            )}
            <div className="ik-info">
              <div className="ik-key">
                <span>Measured</span>
                <span>IK solution</span>
                <span>Target</span>
              </div>
              {sides.map((side) => {
                const live = feedback.arms[side].tcp;
                const part = plan?.arms[side];
                const label = !part
                  ? 'No target'
                  : part.solution
                    ? 'Solved'
                    : part.reason
                      ? 'Unreachable'
                      : 'Plan rejected';
                return (
                  <div className="ik-arm" key={side}>
                    <strong>{side} arm</strong>
                    <span className={part && plan?.error ? 'ik-error' : ''}>{label}</span>
                    <dl>
                      <dt>TCP XYZ · cm</dt>
                      <dd>{xyz(live)}</dd>
                      <dt>Target · cm</dt>
                      <dd>{xyz(part?.target)}</dd>
                      <dt>Live error</dt>
                      <dd>{part ? errors(live, part.target) : '—'}</dd>
                    </dl>
                    {part?.reason && <div className="ik-error">{part.reason}</div>}
                  </div>
                );
              })}
            </div>
          </div>
          {plan?.error && <div className="ik-rejection">{plan.error}</div>}
        </>
      )}
    </section>
  );
}
