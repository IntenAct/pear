import {useState} from 'react';
import {ChevronRight, Clock3, Trash2} from 'lucide-react';
import {Api, ApiError} from './api';
import {countTags, hasTag, TagChip} from './Tags';
import type {Annotation, StreamEvent, Task} from './protocol';
import './History.css';

/** The saved tasks, the one opened and its stored events. */
export function useHistory(refreshTags: () => void, showError: (message: string) => void) {
  const [rows, setRows] = useState<Task[]>([]);
  const [opened, setOpened] = useState<Task | null>(null);
  const [pastEvents, setPastEvents] = useState<StreamEvent[]>([]);
  const [tagFilter, setTagFilter] = useState<string[]>([]);

  async function load() {
    setOpened(null);
    try {
      setRows(await Api.get<Task[]>('/api/history'));
    } catch (e) {
      showError((e as Error).message);
    }
  }

  /** Opens a task with its events. */
  async function open(task: Task) {
    try {
      setPastEvents(await Api.get<StreamEvent[]>(`/api/history/${task.id}/events`));
      setOpened(task);
    } catch (e) {
      if (e instanceof ApiError && e.status === 404) await load();
      else showError((e as Error).message);
    }
  }

  async function remove(id: string) {
    try {
      await Api.request(`/api/history/${id}`, {method: 'DELETE'});
    } catch (e) {
      // Refresh on a stale entry without assuming the server supports deletion.
      if (e instanceof ApiError && e.status === 404) await load();
      showError(`Could not delete task. ${(e as Error).message}`);
      return;
    }
    setRows((old) => old.filter((task) => task.id !== id));
    refreshTags();
  }

  function saveAnnotations(id: string, value: Annotation) {
    setRows((old) => old.map((row) => (row.id === id ? {...row, ...value} : row)));
    setOpened((task) => (task && task.id === id ? {...task, ...value} : task));
    refreshTags();
  }

  const counts = countTags(rows);
  const available = counts.map((item) => item.tag);
  const selected = tagFilter.filter((tag) => hasTag(available, tag));
  const shown = rows.filter((row) => selected.every((tag) => hasTag(row.tags, tag)));
  return {
    rows,
    shown,
    counts,
    opened,
    pastEvents,
    tagFilter: selected,
    setTagFilter,
    load,
    open,
    remove,
    saveAnnotations,
  };
}

export type History = ReturnType<typeof useHistory>;

export function HistoryList({history, currentId}: {history: History; currentId?: string}) {
  const [confirmId, setConfirmId] = useState<string | null>(null);
  const [deleting, setDeleting] = useState(false);

  async function confirmDelete(id: string) {
    setDeleting(true);
    try {
      await history.remove(id);
    } finally {
      setDeleting(false);
      setConfirmId(null);
    }
  }

  if (history.rows.length === 0) return <div className="empty-small">No saved tasks yet.</div>;
  if (history.shown.length === 0) return <div className="empty-small">No tasks have all selected tags.</div>;
  return (
    <div className="history-list">
      {history.shown.map((task) => (
        <div className="history-row" key={task.id}>
          <button className="history-open" onClick={() => history.open(task)} disabled={deleting}>
            <Clock3 size={18} />
            <div>
              <strong>{task.instruction}</strong>
              <span>
                {new Date(task.created * 1000).toLocaleString('en-US')} · {task.model_label || task.model} ·{' '}
                {task.backend === 'fake' ? 'Simulation' : 'Live Robot'}
              </span>
              {!!task.tags?.length && (
                <div className="history-tags">
                  {task.tags.map((tag) => (
                    <TagChip key={tag} tag={tag} />
                  ))}
                </div>
              )}
            </div>
            <ChevronRight size={17} />
          </button>
          <button
            className="history-delete"
            aria-label={`Delete task: ${task.instruction}`}
            title={task.id === currentId ? 'End the current task in Workspace first' : 'Delete task'}
            disabled={deleting || task.id === currentId}
            aria-expanded={confirmId === task.id}
            onClick={() => setConfirmId(confirmId === task.id ? null : task.id)}
          >
            <Trash2 size={16} />
          </button>
          {confirmId === task.id && (
            <div className="history-confirm" role="group" aria-label="Confirm task deletion">
              <p>Permanently delete this task, including its conversation, images and recordings?</p>
              <button className="button" autoFocus disabled={deleting} onClick={() => setConfirmId(null)}>
                Cancel
              </button>
              <button
                className="button danger"
                disabled={deleting || task.id === currentId}
                onClick={() => confirmDelete(task.id)}
              >
                {deleting ? 'Deleting…' : 'Delete permanently'}
              </button>
            </div>
          )}
        </div>
      ))}
    </div>
  );
}
