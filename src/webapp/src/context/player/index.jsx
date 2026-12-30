import { useEffect, useState } from 'react';

import PlayerContext from './context';
import { initSockets } from '../../sockets';
import request from '../../utils/request';

const PlayerProvider = ({ children }) => {
  const [state, setState] = useState({});

  // Initialize sockets for player context
  useEffect(() => (
    initSockets({
      events: ['playerstatus'],
      setState,
    })
  ), []);

  // Also ask for the status when the page loads or is shown again: the live connection may
  // take a moment to deliver it, or may have broken while the page was in the background
  useEffect(() => {
    let active = true;
    const fetchStatus = async () => {
      const { result } = await request('playerstatus');
      if (active && result && typeof result === 'object') {
        setState(current => ({ ...current, playerstatus: result }));
      }
    };
    const handleVisibilityChange = () => {
      if (document.visibilityState === 'visible') {
        fetchStatus();
      }
    };
    fetchStatus();
    document.addEventListener('visibilitychange', handleVisibilityChange);
    return () => {
      active = false;
      document.removeEventListener('visibilitychange', handleVisibilityChange);
    };
  }, []);

  const context = {
    setState,
    state,
  };

  // Should be called <PlayerFunctions.Provider />
  // and `state` should be moved to PlayerStatus.Provider

  return(
      <PlayerContext.Provider value={context}>
        { children }
      </PlayerContext.Provider>
    )
};

export default PlayerProvider;
