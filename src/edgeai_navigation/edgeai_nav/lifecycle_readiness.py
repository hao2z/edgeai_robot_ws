"""Bounded asynchronous lifecycle queries and acknowledged transition retries."""
import math
import time

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.srv import ManageLifecycleNodes


class LifecycleReadiness:
    def __init__(self, node, names, *, poll_s=.25, query_timeout_s=1., retry_s=.25, event=None):
        if not all(math.isfinite(v) and v>0 for v in (poll_s,query_timeout_s,retry_s)):
            raise ValueError('Lifecycle polling/retry intervals must be finite and positive')
        self.node=node;self.poll_s=poll_s;self.query_timeout_s=query_timeout_s;self.retry_s=retry_s
        self.event=event or (lambda phase,**data:None)
        self.clients={name:node.create_client(GetState,name+'/get_state') for name in names}
        self.states={};self.queries={};self.next_query={}
        self.errors={}

    def report(self,name,error):
        reason=str(error)
        if self.errors.get(name)!=reason:
            self.errors[name]=reason
            self.event('LIFECYCLE_RETRY',node=name,reason=reason)

    def invalidate(self):
        """Do not use a state read begun before a completed manager command."""
        for name,(future,_) in self.queries.items():
            if not future.done():self.clients[name].remove_pending_request(future);future.cancel()
        self.queries.clear();self.states.clear();self.next_query.clear()

    def tick(self):
        now=time.monotonic()
        for name,client in self.clients.items():
            if name in self.queries:
                future,sent=self.queries[name]
                if future.done():
                    del self.queries[name]
                    try:
                        self.states[name]=future.result().current_state
                        self.errors.pop(name,None)
                    except Exception as error:
                        self.states.pop(name,None);self.report(name,error)
                    self.next_query[name]=now+self.poll_s
                elif now-sent>=self.query_timeout_s:
                    client.remove_pending_request(future);future.cancel()
                    del self.queries[name]
                    self.states.pop(name,None)
                    self.report(name,'State query response timed out; retrying read only')
            if name not in self.queries and now>=self.next_query.get(name,0) and client.service_is_ready():
                try:self.queries[name]=(client.call_async(GetState.Request()),now)
                except Exception as error:
                    self.states.pop(name,None)
                    self.next_query[name]=now+self.poll_s;self.report(name,error)
        return {name:self.states[name].label if name in self.states else 'state unavailable'
                for name in self.clients if name not in self.states or
                self.states[name].id!=State.PRIMARY_STATE_ACTIVE}

    def close(self):
        for name,(future,_) in self.queries.items():
            if not future.done():self.clients[name].remove_pending_request(future);future.cancel()
        for client in self.clients.values():self.node.destroy_client(client)



class LifecycleStartup:
    """Native manager owns startup; reconcile only after acknowledged partial failure.

    Service discovery and GetState are read-only and may be retried. A pending
    STARTUP/RESUME is never replayed, even when its reply takes a long time.
    """
    def __init__(self,node,manager,names,*,ready=lambda:True,event=None,**settings):
        self.node=node;self.manager=manager;self.ready=ready
        self.probe=LifecycleReadiness(node,names,event=event,**settings)
        self.client=node.create_client(ManageLifecycleNodes,manager)
        self.pending=None;self.next_attempt=0.;self.failed_command=False
        self.reconcile_clients={};self.reconcile_pending=None;self.reconciling=False

    def tick(self):
        # A manager transition may block a node callback for expensive setup.
        # Do not accumulate GetState requests behind that same transition.
        missing=self.probe.tick() if self.pending is None and self.reconcile_pending is None else {}
        now=time.monotonic()
        if self.reconcile_pending is not None:
            name,future=self.reconcile_pending
            if not future.done():return False
            self.reconcile_pending=None
            try:
                self.probe.event('LIFECYCLE_RECONCILE_RESULT',node=name,success=future.result().success)
            except Exception as error:
                raise RuntimeError('Lifecycle reconciliation outcome unknown: '+name) from error
            self.probe.invalidate();self.next_attempt=now+self.probe.retry_s
            return False
        if self.pending is not None:
            if not self.pending.done():return False
            pending=self.pending;self.pending=None
            try:
                success=pending.result().success
                self.failed_command=not success
                self.probe.event('LIFECYCLE_STARTUP_RESULT',manager=self.manager,
                                 success=success)
            except Exception as error:
                # Outcome unknown: do not infer that a lifecycle mutation failed
                # and issue a conflicting reset.
                self.probe.report(self.manager,error)
                raise RuntimeError('Lifecycle command outcome unknown: '+self.manager) from error
            # Even an acknowledged success must be checked against fresh state.
            self.probe.invalidate();self.next_attempt=now+self.probe.retry_s
            return False
        if not missing and not self.failed_command:return True
        if (now<self.next_attempt or len(self.probe.states)!=len(self.probe.clients)
                or not self.client.service_is_ready() or not self.ready()):return False
        states=[state.id for state in self.probe.states.values()]
        if all(s==State.PRIMARY_STATE_UNCONFIGURED for s in states):
            self.reconciling=False
            command=ManageLifecycleNodes.Request.STARTUP
        elif not self.reconciling and all(s==State.PRIMARY_STATE_INACTIVE for s in states):
            command=ManageLifecycleNodes.Request.RESUME
        elif self.failed_command and any(s==State.PRIMARY_STATE_ACTIVE for s in states):
            # Keep native bond bookkeeping for activation/bond failures.
            command=ManageLifecycleNodes.Request.RESET
        elif self.failed_command and all(s in (
                State.PRIMARY_STATE_ACTIVE,State.PRIMARY_STATE_INACTIVE,
                State.PRIMARY_STATE_UNCONFIGURED) for s in states):
            # Native RESET deactivates every node, including UNCONFIGURED ones,
            # and aborts on their invalid transition. After an acknowledged
            # failed manager command, reconcile only legal node transitions.
            self.reconciling=True
            for name in reversed(list(self.probe.clients)):
                state=self.probe.states[name].id
                if state==State.PRIMARY_STATE_UNCONFIGURED:continue
                client=self.reconcile_clients.get(name)
                if client is None:
                    client=self.node.create_client(ChangeState,name+'/change_state')
                    self.reconcile_clients[name]=client
                if not client.service_is_ready():return False
                request=ChangeState.Request()
                request.transition.id=(Transition.TRANSITION_DEACTIVATE if state==State.PRIMARY_STATE_ACTIVE
                                       else Transition.TRANSITION_CLEANUP)
                try:self.reconcile_pending=(name,client.call_async(request))
                except Exception as error:
                    self.next_attempt=now+self.probe.retry_s;self.probe.report(name,error)
                    return False
                self.probe.event('LIFECYCLE_RECONCILE_REQUEST',node=name,transition=int(request.transition.id))
                return False
        else:return False  # A native manager may still be executing a transition.
        try:
            self.pending=self.client.call_async(ManageLifecycleNodes.Request(command=command))
            self.probe.event('LIFECYCLE_STARTUP_REQUEST',manager=self.manager,command=int(command))
        except Exception as error:
            self.next_attempt=now+self.probe.retry_s;self.probe.report(self.manager,error)
        return False

    def close(self):
        if self.pending is not None and not self.pending.done():
            self.client.remove_pending_request(self.pending);self.pending.cancel()
        if self.reconcile_pending is not None:
            name,future=self.reconcile_pending
            if not future.done():self.reconcile_clients[name].remove_pending_request(future);future.cancel()
        for client in self.reconcile_clients.values():self.node.destroy_client(client)
        self.probe.close();self.node.destroy_client(self.client)
